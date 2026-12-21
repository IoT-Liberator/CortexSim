//! Cortex-M4F floating-point system registers at 0xE000EF30-0xE000EF4F:
//! FPCCR (0x04), FPCAR (0x08), FPDSCR (0x0C), MVFR0 (0x10), MVFR1 (0x14).
//! New code of this repository (Apache-2.0 OR MIT, like the crate it lives in).

use super::Peripheral;
use crate::system::System;

pub struct FpuRegs {
    /// ASPEN (31) and LSPEN (30) set at reset; LSPACT (0), USER (1),
    /// THREAD (3) and the *RDY bits are hardware-written.
    pub fpccr: u32,
    pub fpcar: u32,
    /// Default AHP/DN/FZ/RMode copied into FPSCR on exception entry.
    pub fpdscr: u32,
}

impl Default for FpuRegs {
    fn default() -> Self {
        Self { fpccr: 0xC000_0000, fpcar: 0, fpdscr: 0 }
    }
}

/// MVFR0/MVFR1 of the Cortex-M4 FPv4-SP (ARM DDI 0439 §7.3).
pub const MVFR0_M4F: u32 = 0x1011_0021;
pub const MVFR1_M4F: u32 = 0x1100_0011;

impl Peripheral for FpuRegs {
    fn peek(&self, offset: u32) -> Option<u32> {
        match offset {
            0x04 => Some(self.fpccr),
            0x08 => Some(self.fpcar),
            0x0C => Some(self.fpdscr),
            0x10 => Some(MVFR0_M4F),
            0x14 => Some(MVFR1_M4F),
            _ => None,
        }
    }
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match self.peek(offset) {
            Some(v) => v,
            None => {
                sys.strict_unmodelled(0xE000_EF30 + offset, false);
                0
            }
        }
    }
    fn write(&mut self, sys: &System, offset: u32, value: u32) {
        match offset {
            // The core writes LSPACT/USER/THREAD through this path too.
            0x04 => self.fpccr = value & 0xC000_017B,
            0x08 => self.fpcar = value & !7,
            0x0C => self.fpdscr = value & 0x07C0_0000,
            _ => sys.strict_unmodelled(0xE000_EF30 + offset, true),
        }
    }
}
