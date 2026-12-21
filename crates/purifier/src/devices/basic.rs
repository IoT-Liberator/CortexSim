//! Device models of the AC-M6-B01 board. Behaviour follows the device
//! datasheets as far as the firmware uses it; values are fixed defaults
//! (21.5 °C, 40 %RH, PM2.5 86 µg/m³).

use pemu_core::f4::{I2cDevice, SpiDevice};
use pemu_core::system::System;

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

