//! Registers that are only remembered: clock and function gates, and one
//! page of settings software saves and restores. FW: which offsets exist
//! and which bits switch on UART0 comes from facts about how one
//! application uses them (docs/chips/RTL8762C.md). They start at 0
//! (INFERRED; the boot code may leave others on). Every other offset of the
//! pages is reported.
//!
//! Only UART0 looks at its gate: used without it, it is reported. The other
//! blocks work ungated, because their gate bits, or what the boot code
//! leaves on, are UNKNOWN.
//!
//! New code of this repository.

use super::narrow;
use crate::peripherals::Peripheral;
use crate::system::System;

/// Function gates, then clock gates (offsets from 0x40000200).
const GATES: [u32; 12] = [0x0C, 0x10, 0x14, 0x18, 0x1C, 0x20, 0x2C, 0x30, 0x34, 0x38, 0x148, 0x160];
const SETTINGS: [u32; 2] = [0x0C, 0x24];

pub struct Remembered {
    base: u32,
    offsets: &'static [u32],
    v: [u32; 12],
    gates: bool,
}

impl Remembered {
    pub fn gates(base: u32) -> Self {
        Remembered { base, offsets: &GATES, v: [0; 12], gates: true }
    }
    pub fn settings(base: u32) -> Self {
        Remembered { base, offsets: &SETTINGS, v: [0; 12], gates: false }
    }
    fn publish(&self, sys: &System) {
        if self.gates {
            let at = |o: u32| self.v[GATES.iter().position(|g| *g == o).unwrap()];
            sys.p.f4.rtl.uart0_on.set(at(0x18) & 1 != 0 && at(0x34) & 3 == 3);
        }
    }
}

impl Peripheral for Remembered {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match self.offsets.iter().position(|o| *o == offset) {
            Some(i) => self.v[i],
            None => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        match self.offsets.iter().position(|o| *o == offset) {
            Some(i) => self.v[i] = v,
            None => sys.strict_unmodelled(self.base + offset, true),
        }
        self.publish(sys);
    }
    fn write_sized(&mut self, sys: &System, offset: u32, size: u8, v: u32) {
        if !narrow(sys, self.base + offset, size, false) {
            self.write(sys, offset, v)
        }
    }
    fn schedules(&self) -> bool {
        false
    }
    fn reset_model(&mut self, sys: &System) {
        self.v = [0; 12];
        self.publish(sys);
    }
}

/// One read-only word whose low half software mixes into a random seed.
/// What it is, is UNKNOWN; the host chooses it (`Shared::seed_word`).
pub struct SeedWord {
    pub base: u32,
}

impl Peripheral for SeedWord {
    fn read(&mut self, sys: &System, _: u32) -> u32 {
        sys.p.f4.rtl.seed_word.get()
    }
    fn write(&mut self, sys: &System, offset: u32, _: u32) {
        sys.strict_unmodelled(self.base + offset, true);
    }
    fn schedules(&self) -> bool {
        false
    }
}
