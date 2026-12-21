//! Device models of the AC-M6-B01 board. Behaviour follows the device
//! datasheets as far as the firmware uses it; values are fixed defaults
//! (21.5 °C, 40 %RH, PM2.5 86 µg/m³).

use pemu_core::f4::{I2cDevice, SpiDevice};
use pemu_core::system::System;

/// SHT3x humidity/temperature sensor (periodic mode 0x2126, fetch 0xE000).
pub struct Sht3x {
    pub temp_deci_c: i32,
    pub rh_permille: u32,
    periodic: bool,
    armed: bool,
    cmd: Vec<u8>,
    out: Vec<u8>,
    pos: usize,
    pub frames_read: u64,
    pub unknown_commands: u64,
}

impl Sht3x {
    pub fn new() -> Self {
        Sht3x { temp_deci_c: 215, rh_permille: 400, periodic: false, armed: false, cmd: vec![], out: vec![], pos: 0, frames_read: 0, unknown_commands: 0 }
    }
    fn crc(a: u8, b: u8) -> u8 {
        let mut crc = 0xFFu8;
        for v in [a, b] {
            crc ^= v;
            for _ in 0..8 {
                crc = if crc & 0x80 != 0 { (crc << 1) ^ 0x31 } else { crc << 1 };
            }
        }
        crc
    }
    fn encode(value: i64, scale: i64) -> u16 {
        if value <= 0 { 0 } else { ((value * 65535 + scale - 1) / scale).min(65534) as u16 }
    }
    fn command(&mut self) {
        for c in self.cmd.chunks(2) {
            match c {
                [0x21, 0x26] => self.periodic = true,
                [0xE0, 0x00] => self.armed = true,
                _ => self.unknown_commands += 1,
            }
        }
        self.cmd.clear();
    }
}

impl I2cDevice for Sht3x {
    fn start(&mut self, _sys: &System, read: bool) -> bool {
        self.command();
        if read {
            self.out = vec![0xFF; 6];
            if self.periodic && self.armed {
                let t = Self::encode(self.temp_deci_c as i64 + 450, 1750);
                let rh = Self::encode(self.rh_permille as i64, 1000);
                self.out = vec![(t >> 8) as u8, t as u8, Self::crc((t >> 8) as u8, t as u8), (rh >> 8) as u8, rh as u8, Self::crc((rh >> 8) as u8, rh as u8)];
                self.frames_read += 1;
            }
            self.armed = false;
            self.pos = 0;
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
    fn stop(&mut self, _sys: &System) {
        self.command();
    }
}

/// 24C64-style EEPROM: 8 KiB, two address bytes, 32-byte pages
/// (writes wrap within the page). Write cycle time is not modelled.
pub struct Ee24 {
    pub memory: Vec<u8>,
    pending: Vec<u8>,
    pointer: usize,
    pub data_writes: u64,
}

impl Ee24 {
    pub fn new() -> Self {
        Ee24 { memory: vec![0xFF; 8192], pending: vec![], pointer: 0, data_writes: 0 }
    }
    fn commit(&mut self) {
        if self.pending.len() < 2 {
            self.pending.clear();
            return;
        }
        self.pointer = ((self.pending[0] as usize) << 8 | self.pending[1] as usize) & 8191;
        for i in 2..self.pending.len() {
            self.memory[self.pointer] = self.pending[i];
            self.data_writes += 1;
            self.pointer = (self.pointer & !31) | ((self.pointer + 1) & 31);
        }
        self.pending.clear();
    }
}

impl I2cDevice for Ee24 {
    fn start(&mut self, _sys: &System, _read: bool) -> bool {
        self.commit();
        true
    }
    fn write(&mut self, _sys: &System, byte: u8) -> bool {
        self.pending.push(byte);
        true
    }
    fn read(&mut self, _sys: &System) -> u8 {
        let b = self.memory[self.pointer];
        self.pointer = (self.pointer + 1) & 8191;
        b
    }
    fn stop(&mut self, _sys: &System) {
        self.commit();
    }
}

/// Touch controller at 0x10: register 0x15 reads the touch state.
pub struct Touch {
    register: u8,
    pub touched: bool,
    pub status_reads: u64,
}

impl Touch {
    pub fn new() -> Self {
        Touch { register: 0, touched: false, status_reads: 0 }
    }
}

impl I2cDevice for Touch {
    fn start(&mut self, _sys: &System, _read: bool) -> bool {
        true
    }
    fn write(&mut self, _sys: &System, byte: u8) -> bool {
        self.register = byte;
        true
    }
    fn read(&mut self, _sys: &System) -> u8 {
        if self.register == 0x15 {
            self.status_reads += 1;
            u8::from(self.touched)
        } else {
            0
        }
    }
}

/// SSD1327 OLED on SPI2: a sink that counts command and data bytes by the
/// D/C line (PB14) and keeps the GDDRAM writes as a frame checksum.
pub struct Ssd1327 {
    pub commands: u64,
    pub data: u64,
    pub digest: u32,
}

impl Ssd1327 {
    pub fn new() -> Self {
        Ssd1327 { commands: 0, data: 0, digest: 0x811C_9DC5 }
    }
}

impl SpiDevice for Ssd1327 {
    fn transfer(&mut self, sys: &System, mosi: u8) -> u8 {
        if sys.p.f4.level(1, 14) {
            self.data += 1;
            self.digest = (self.digest ^ mosi as u32).wrapping_mul(0x0100_0193);
        } else {
            self.commands += 1;
        }
        0
    }
}

/// PMS particulate sensor frame (32 bytes, 0x42 0x4D, PM2.5 at 6..8).
pub fn pms_frame(pm25: u16) -> [u8; 32] {
    let mut f = [0u8; 32];
    f[0] = 0x42;
    f[1] = 0x4D;
    f[3] = 0x1C;
    f[6] = (pm25 >> 8) as u8;
    f[7] = pm25 as u8;
    let sum: u32 = f[..30].iter().map(|&b| b as u32).sum();
    f[30] = (sum >> 8) as u8;
    f[31] = sum as u8;
    f
}
