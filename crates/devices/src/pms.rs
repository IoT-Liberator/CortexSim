//! Laser particulate sensor on a UART (9600 8N1), sending the 32-byte
//! Plantower frame (kind byte 0x42/0x43/0x44, 0x4D, length 28, thirteen
//! big-endian words, 16-bit sum) on its own schedule, one byte per
//! character time on the wire.
//!
//! - Plantower commands (`42 4D cmd dh dl sum`): 0xE4 sleep (00) / wake
//!   (01), 0xE1 passive (00) / active (01), 0xE2 read in passive mode;
//! - the header-0x43 kind is a Cubic PM2008MZ: it also answers Cubic read
//!   requests (`11 LEN CMD .. CS`: 0x1E version, 0x1F serial number, 0x07
//!   calibration, 0x0B measurement without data), and its first request
//!   stops its stream until a low pulse of at least 1 s on the SET line
//!   (observed on a real sensor);
//! - the SET line low puts a Plantower sensor to sleep; it streams again
//!   `wake_ms` after SET goes high.
//!
//! What a particular sensor reports (frame kind, readings, answers to Cubic
//! requests) is the consumer's [`PmsConfig`]. Scriptable faults: corrupt
//! checksum, garbage bytes, truncated frames, silence.

use super::{Device, Io};
use cortexsim_core::f4::PinEvent;
use std::collections::VecDeque;

const PS_PER_MS: u64 = 1_000_000_000;

/// The payload of the answer to each Cubic request; empty by default.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct CubicAnswers {
    /// To 0x1E (version).
    pub version: Vec<u8>,
    /// To 0x1F (serial number).
    pub serial: Vec<u8>,
    /// To 0x07 (calibration).
    pub calibration: Vec<u8>,
}

/// What a particular sensor reports. The default is a Plantower sensor
/// (frame kind 0x42) that reads zero and has no Cubic answers.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PmsConfig {
    /// Frame kind byte: 0x42, 0x43 (Cubic) or 0x44.
    pub header: u8,
    pub pm1: u16,
    pub pm25: u16,
    pub pm10: u16,
    pub cubic: CubicAnswers,
}

impl Default for PmsConfig {
    fn default() -> Self {
        PmsConfig { header: 0x42, pm1: 0, pm25: 0, pm10: 0, cubic: CubicAnswers::default() }
    }
}

pub struct Pms {
    pub uart: usize,
    pub uart_base: u32,
    /// SET line (port, pin).
    pub set_pin: (u8, u8),
    pub baud: u32,
    // Scriptable.
    pub header: u8,
    pub pm1: u16,
    pub pm25: u16,
    pub pm10: u16,
    /// Data words 4-13: what they mean depends on the sensor (H44 frames
    /// carry a coarse index in word 4 and a flag in word 13).
    pub words: [u16; 10],
    pub cubic: CubicAnswers,
    pub period_ms: u64,
    pub enabled: bool,
    pub corrupt_checksum: bool,
    pub wake_ms: u64,
    // State.
    awake: bool,
    active: bool,
    /// Cubic sensors: stream stopped by a request.
    stopped_by_request: bool,
    set_low_since_ps: Option<u64>,
    next_frame_ps: u64,
    /// Bytes to put on the line: (start time, byte).
    tx: VecDeque<(u64, u8)>,
    line_free_ps: u64,
    rx: Vec<u8>,
    // Observations.
    pub frames_sent: u64,
    pub bytes_sent: u64,
    pub requests: u64,
}

impl Pms {
    pub fn new(uart: usize, uart_base: u32, set_pin: (u8, u8), config: PmsConfig) -> Self {
        let PmsConfig { header, pm1, pm25, pm10, cubic } = config;
        Pms {
            uart,
            uart_base,
            set_pin,
            baud: 9600,
            header,
            pm1,
            pm25,
            pm10,
            words: [0; 10],
            cubic,
            period_ms: 1000,
            enabled: true,
            corrupt_checksum: false,
            wake_ms: 0,
            awake: true,
            active: true,
            stopped_by_request: false,
            set_low_since_ps: None,
            next_frame_ps: 1000 * PS_PER_MS,
            tx: VecDeque::new(),
            line_free_ps: 0,
            rx: vec![],
            frames_sent: 0,
            bytes_sent: 0,
            requests: 0,
        }
    }

    /// Asleep until the SET line rises: for a line that the host may
    /// hold low from the start, which is no change of its level.
    pub fn start_asleep(&mut self) {
        self.awake = false;
    }

    fn char_ps(&self) -> u64 {
        10 * 1_000_000_000_000 / self.baud as u64
    }

    pub fn frame(&self) -> [u8; 32] {
        let mut f = [0u8; 32];
        f[0] = self.header;
        f[1] = 0x4D;
        f[3] = 0x1C;
        // Data words 1-3 (standard particle, CF=1): PM1.0, PM2.5, PM10;
        // the other ten words are zero by default.
        for (i, v) in [self.pm1, self.pm25, self.pm10].iter().chain(&self.words).enumerate() {
            f[4 + 2 * i] = (v >> 8) as u8;
            f[5 + 2 * i] = *v as u8;
        }
        let sum: u32 = f[..30].iter().map(|&b| b as u32).sum();
        f[30] = (sum >> 8) as u8;
        f[31] = if self.corrupt_checksum { !(sum as u8) } else { sum as u8 };
        f
    }

    /// Queue bytes on the line from `now_ps`, back to back.
    pub fn send(&mut self, now_ps: u64, bytes: &[u8]) {
        let mut t = self.line_free_ps.max(now_ps);
        for &b in bytes {
            self.tx.push_back((t, b));
            t += self.char_ps();
        }
        self.line_free_ps = t;
    }
    pub fn send_garbage(&mut self, now_ps: u64, count: u32) {
        let g: Vec<u8> = (0..count).map(|i| 0x80 | (i & 0x3F) as u8).collect();
        self.send(now_ps, &g);
    }
    pub fn send_truncated(&mut self, now_ps: u64, count: usize) {
        let f = self.frame();
        self.send(now_ps, &f[..count.min(32)]);
    }

    fn streaming(&self) -> bool {
        self.enabled && self.awake && self.active && !self.stopped_by_request
    }

    fn cubic_answer(&mut self, now_ps: u64, cmd: u8) {
        let data: Vec<u8> = match cmd {
            0x1E => self.cubic.version.clone(),
            0x1F => self.cubic.serial.clone(),
            0x07 => self.cubic.calibration.clone(),
            0x0B => vec![],
            _ => return,
        };
        let mut f = vec![0x16, data.len() as u8 + 1, cmd];
        f.extend(&data);
        let s: u32 = f.iter().map(|&b| b as u32).sum();
        f.push((256 - s % 256) as u8);
        self.send(now_ps, &f);
    }

    fn take_rx(&mut self, now_ps: u64) {
        loop {
            match self.rx.first() {
                None => return,
                Some(0x11) if self.header == 0x43 => {
                    if self.rx.len() < 2 || self.rx.len() < self.rx[1] as usize + 3 {
                        return;
                    }
                    let n = self.rx[1] as usize + 3;
                    let req: Vec<u8> = self.rx.drain(..n).collect();
                    if req.iter().map(|&b| b as u32).sum::<u32>() % 256 == 0 {
                        self.requests += 1;
                        self.stopped_by_request = true;
                        self.cubic_answer(now_ps, req[2]);
                    }
                }
                Some(0x42) => {
                    if self.rx.len() < 7 {
                        return;
                    }
                    let c: Vec<u8> = self.rx.drain(..7).collect();
                    let sum: u32 = c[..5].iter().map(|&b| b as u32).sum();
                    if c[1] != 0x4D || (c[5] as u32) << 8 | c[6] as u32 != sum {
                        continue;
                    }
                    self.requests += 1;
                    match (c[2], c[4]) {
                        (0xE4, 0) => self.awake = false,
                        (0xE4, 1) => {
                            self.awake = true;
                            self.next_frame_ps = now_ps + self.wake_ms.max(1) * PS_PER_MS;
                        }
                        (0xE1, m) => self.active = m == 1,
                        (0xE2, _) if self.awake => {
                            let f = self.frame();
                            self.send(now_ps, &f);
                            self.frames_sent += 1;
                        }
                        _ => {}
                    }
                }
                Some(_) => {
                    self.rx.remove(0);
                }
            }
        }
    }

    /// A byte the MCU sent to the sensor.
    pub fn receive(&mut self, now_ps: u64, byte: u8) {
        self.rx.push(byte);
        self.take_rx(now_ps);
    }
}

impl Device for Pms {
    fn pin(&mut self, io: &Io, e: &PinEvent) {
        if (e.port, e.pin) != self.set_pin {
            return;
        }
        let t = io.ps(e.cycle);
        if !e.level {
            self.set_low_since_ps = Some(t);
            if self.header != 0x43 {
                self.awake = false;
            }
        } else {
            let low_for = self.set_low_since_ps.take().map_or(0, |s| t - s);
            if low_for >= 1000 * PS_PER_MS {
                self.stopped_by_request = false;
            }
            if !self.awake {
                // The stream keeps its phase; a wake-up delay only pushes
                // the next frame later.
                self.awake = true;
                self.next_frame_ps = self.next_frame_ps.max(t + self.wake_ms * PS_PER_MS);
            }
        }
    }

    fn uart(&mut self, io: &Io, index: usize, byte: u8, cycle: u64) {
        if index == self.uart {
            self.receive(io.ps(cycle), byte);
        }
    }

    fn next_ps(&self) -> Option<u64> {
        let byte = self.tx.front().map(|b| b.0);
        let frame = (self.period_ms != 0 && self.streaming()).then_some(self.next_frame_ps);
        match (byte, frame) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    fn act(&mut self, io: &Io, now_ps: u64) {
        if self.period_ms != 0 && now_ps >= self.next_frame_ps {
            if self.streaming() {
                let f = self.frame();
                self.send(self.next_frame_ps, &f);
                self.frames_sent += 1;
            }
            while self.next_frame_ps <= now_ps {
                self.next_frame_ps += self.period_ms * PS_PER_MS;
            }
        }
        while let Some(&(t, b)) = self.tx.front() {
            if t > now_ps {
                break;
            }
            self.tx.pop_front();
            self.bytes_sent += 1;
            io.uart_send(self.uart, self.uart_base, b);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sensor(config: PmsConfig) -> Pms {
        Pms::new(6, 0, (0, 15), config)
    }

    #[test]
    fn plantower_frame_layout_and_sum() {
        let p = sensor(PmsConfig { pm25: 1234, ..PmsConfig::default() });
        let f = p.frame();
        assert_eq!(&f[..4], &[0x42, 0x4D, 0x00, 0x1C]);
        assert_eq!((f[6] as u16) << 8 | f[7] as u16, 1234);
        let sum: u32 = f[..30].iter().map(|&b| b as u32).sum();
        assert_eq!((f[30] as u32) << 8 | f[31] as u32, sum);
    }

    #[test]
    fn bytes_are_paced_at_the_character_time() {
        let mut p = sensor(PmsConfig::default());
        p.send(0, &[1, 2, 3]);
        let t: Vec<u64> = p.tx.iter().map(|b| b.0).collect();
        assert_eq!(t[1] - t[0], 1_041_666_666);
        assert_eq!(t[2] - t[1], 1_041_666_666);
    }

    #[test]
    fn cubic_request_stops_the_stream_and_answers() {
        let cubic = CubicAnswers { serial: vec![9, 8, 7, 6, 5, 4, 3, 2, 1, 0], ..CubicAnswers::default() };
        let mut p = sensor(PmsConfig { header: 0x43, cubic, ..PmsConfig::default() });
        for b in [0x11, 0x01, 0x1F, 0xCF] {
            p.receive(0, b);
        }
        assert!(p.stopped_by_request);
        let a: Vec<u8> = p.tx.iter().map(|b| b.1).collect();
        assert_eq!(&a[..3], &[0x16, 0x0B, 0x1F]);
        assert_eq!(a[3..a.len() - 1], [9, 8, 7, 6, 5, 4, 3, 2, 1, 0]);
        assert_eq!(a.iter().map(|&b| b as u32).sum::<u32>() % 256, 0);
    }

    #[test]
    fn a_sensor_started_asleep_waits_for_its_line() {
        let m = cortexsim_core::mcu::Mcu::new(&cortexsim_core::chip::STM32F412RE);
        let mut p = sensor(PmsConfig::default());
        p.start_asleep();
        assert_eq!(p.next_ps(), None);
        p.pin(&Io::new(&m.sys), &PinEvent { cycle: 0, port: 0, pin: 15, level: true });
        assert!(p.next_ps().is_some());
    }

    #[test]
    fn plantower_sleep_command() {
        let mut p = sensor(PmsConfig::default());
        let mut c = vec![0x42, 0x4D, 0xE4, 0x00, 0x00];
        let s: u32 = c.iter().map(|&b| b as u32).sum();
        c.extend([(s >> 8) as u8, s as u8]);
        for b in c {
            p.receive(0, b);
        }
        assert!(!p.streaming());
    }
}
