//! Capacitive touch controller on I2C (0x10 on the 3H): register 0x15
//! reads the key state in bit 0, and the interrupt output pulses high on
//! every state change. The part is not identified; the register and the
//! pulse are what the firmware repository's Renode model and driver use.
//! The pulse width (`irq_pulse_us`) is a placeholder.
//!
//! Touches are scripted like the switches: a state change at a time, or a
//! touch of a given length.

use super::{Device, Io};
use cortexsim_core::f4::I2cDevice;
use cortexsim_core::soc::Context;
use std::collections::VecDeque;

const PS_PER_US: u64 = 1_000_000;

pub struct Touch {
    pub irq: (u8, u8),
    pub irq_pulse_us: u64,
    pub touched: bool,
    register: u8,
    plan: VecDeque<(u64, bool)>,
    irq_low_at: Option<u64>,
    // Observations.
    pub status_reads: u64,
    pub irq_pulses: u64,
}

impl Touch {
    pub fn new(irq: (u8, u8)) -> Self {
        Touch { irq, irq_pulse_us: 20, touched: false, register: 0, plan: VecDeque::new(), irq_low_at: None, status_reads: 0, irq_pulses: 0 }
    }
    /// Touch (true) or release at `at_ps`.
    pub fn set_at(&mut self, at_ps: u64, touched: bool) {
        self.plan.push_back((at_ps, touched));
        self.plan.make_contiguous().sort_by_key(|p| p.0);
    }
    /// A touch of `hold_ms` from `at_ps`.
    pub fn touch_for(&mut self, at_ps: u64, hold_ms: u64) {
        self.set_at(at_ps, true);
        self.set_at(at_ps + hold_ms * 1_000 * PS_PER_US, false);
    }
}

impl I2cDevice for Touch {
    fn start(&mut self, _ctx: &dyn Context, _read: bool) -> bool {
        true
    }
    fn write(&mut self, _ctx: &dyn Context, byte: u8) -> bool {
        self.register = byte;
        true
    }
    fn read(&mut self, _ctx: &dyn Context) -> u8 {
        if self.register == 0x15 {
            self.status_reads += 1;
            u8::from(self.touched)
        } else {
            0
        }
    }
}

impl Device for Touch {
    fn next_ps(&self) -> Option<u64> {
        match (self.plan.front().map(|p| p.0), self.irq_low_at) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }
    fn act(&mut self, io: &Io, now_ps: u64) {
        if self.irq_low_at.is_some_and(|t| t <= now_ps) {
            self.irq_low_at = None;
            io.drive(self.irq.0, self.irq.1, Some(false));
        }
        while let Some(&(t, v)) = self.plan.front() {
            if t > now_ps {
                break;
            }
            self.plan.pop_front();
            if v != self.touched {
                self.touched = v;
                self.irq_pulses += 1;
                io.drive(self.irq.0, self.irq.1, Some(true));
                self.irq_low_at = Some(t + self.irq_pulse_us * PS_PER_US);
            }
        }
    }
}
