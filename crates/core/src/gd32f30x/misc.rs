//! CRC calculation unit (UM ch. 9) and the MCU debug registers (UM 11.4).

use crate::peripherals::Peripheral;
use crate::system::System;

/// CRC-32 with polynomial 0x04C11DB7 over whole words, MSB first.
pub struct Crc {
    base: u32,
    data: u32,
    free: u32,
}

impl Crc {
    pub fn new(base: u32) -> Self {
        Crc { base, data: 0xFFFF_FFFF, free: 0 }
    }
}

impl Peripheral for Crc {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => self.data,
            0x04 => self.free,
            0x08 => 0,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        match offset {
            0x00 => {
                self.data ^= v;
                for _ in 0..32 {
                    self.data = self.data << 1 ^ if self.data >> 31 != 0 { 0x04C1_1DB7 } else { 0 };
                }
            }
            0x04 => self.free = v & 0xFF,
            0x08 => {
                if v & !1 != 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                }
                // RST reloads DATA and leaves FDATA alone.
                if v & 1 != 0 {
                    self.data = 0xFFFF_FFFF;
                }
            }
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }

    fn reset_model(&mut self, _sys: &System) {
        *self = Crc::new(self.base);
    }
}

pub struct Dbg {
    base: u32,
    id: u32,
    ctl: u32,
}

impl Dbg {
    pub fn new(base: u32, id: u32) -> Self {
        Dbg { base, id, ctl: 0 }
    }
}

impl Peripheral for Dbg {
    /// Reset by power-on only.
    fn system_reset(&mut self, _sys: &System) {}

    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => self.id,
            0x04 => self.ctl,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        match offset {
            // The hold bits only act while a debugger halts the core; the
            // trace pins are not modelled.
            0x04 => {
                if v & 0xE0 != 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                }
                self.ctl = v;
            }
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }
}
