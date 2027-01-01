//! DBGMCU: the identification code and the debug freeze bits.

use crate::peripherals::Peripheral;
use crate::system::System;

pub struct Dbgmcu {
    base: u32,
    idcode: u32,
    cr: u32,
    apb1_fz: u32,
    apb2_fz: u32,
}

impl Dbgmcu {
    pub fn new(base: u32, idcode: u32) -> Self {
        Dbgmcu { base, idcode, cr: 0, apb1_fz: 0, apb2_fz: 0 }
    }
}

impl Peripheral for Dbgmcu {
    fn schedules(&self) -> bool {
        false
    }
    /// DBGMCU is reset by power-on only (RM0402 §30.16).
    fn system_reset(&mut self, _sys: &System) {}
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => self.idcode,
            0x04 => self.cr,
            0x08 => self.apb1_fz,
            0x0C => self.apb2_fz,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        match offset {
            0x00 => {}
            // Debug-in-low-power and freeze bits have no effect without a
            // debugger halting the core.
            0x04 => self.cr = v & 0xE7,
            0x08 => self.apb1_fz = v & 0x07E0_1DFF,
            0x0C => self.apb2_fz = v & 0x0007_0003,
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }
}
