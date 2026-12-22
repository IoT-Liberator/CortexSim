//! Touch key controller of the Elite (I2C 0x15): register 0x22 holds the
//! touched keys in its low nibble, and an interrupt line is low while a
//! key is touched. The register is what the firmware repository found in
//! the stock image. That the line stays low for the whole touch is
//! INFERRED from its Renode scenario; the part is not identified.

use super::{Device, Io};
use cortexsim_core::f4::I2cDevice;
use cortexsim_core::system::System;
use std::collections::VecDeque;

pub const ADDRESS: u8 = 0x15;
const STATUS: u8 = 0x22;

pub struct TouchKeys {
    pub irq: (u8, u8),
    /// Keys touched now (bit per key).
    pub keys: u8,
    register: u8,
    plan: VecDeque<(u64, u8)>,
    pub status_reads: u64,
}

impl TouchKeys {
    pub fn new(irq: (u8, u8)) -> Self {
        TouchKeys { irq, keys: 0, register: 0, plan: VecDeque::new(), status_reads: 0 }
    }
    /// The keys touched from `at_ps` on.
    pub fn set_at(&mut self, at_ps: u64, keys: u8) {
        self.plan.push_back((at_ps, keys & 0xF));
        self.plan.make_contiguous().sort_by_key(|p| p.0);
    }
}

impl I2cDevice for TouchKeys {
    fn start(&mut self, _sys: &System, _read: bool) -> bool {
        true
    }
    fn write(&mut self, _sys: &System, byte: u8) -> bool {
        self.register = byte;
        true
    }
    fn read(&mut self, _sys: &System) -> u8 {
        if self.register != STATUS {
            return 0;
        }
        self.status_reads += 1;
        self.keys
    }
}

impl Device for TouchKeys {
    fn next_ps(&self) -> Option<u64> {
        self.plan.front().map(|p| p.0)
    }
    fn act(&mut self, io: &Io, now_ps: u64) {
        while self.plan.front().is_some_and(|p| p.0 <= now_ps) {
            self.keys = self.plan.pop_front().unwrap().1;
            io.drive(self.irq.0, self.irq.1, Some(self.keys == 0));
        }
    }
}
