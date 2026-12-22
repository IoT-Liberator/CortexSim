//! A mechanical contact on an input pin: the filter-door switch and the
//! rear push button. `active_high`: the level while actuated (door open
//! reads 1 on PB4; the button pulls PC12 low).
//!
//! Scripted actuations are queued with their times so a press of a given
//! length lands exactly, and contact bounce can be injected.

use super::{Device, Io};
use std::collections::VecDeque;

pub struct Switch {
    pub port: u8,
    pub pin: u8,
    pub active_high: bool,
    pub actuated: bool,
    /// Pending changes: (time, actuated).
    plan: VecDeque<(u64, bool)>,
    pub changes: u64,
}

impl Switch {
    pub fn new(port: u8, pin: u8, active_high: bool) -> Self {
        Switch { port, pin, active_high, actuated: false, plan: VecDeque::new(), changes: 0 }
    }
    /// The level the pin sits at for a state.
    pub fn level(&self, actuated: bool) -> bool {
        actuated == self.active_high
    }
    /// Actuate (true) or release at time `at_ps` (now or later).
    pub fn set_at(&mut self, at_ps: u64, actuated: bool) {
        self.plan.push_back((at_ps, actuated));
        self.plan.make_contiguous().sort_by_key(|p| p.0);
    }
    /// A press of `hold_ms` starting at `at_ps`.
    pub fn press_for(&mut self, at_ps: u64, hold_ms: u64) {
        self.set_at(at_ps, true);
        self.set_at(at_ps + hold_ms * 1_000_000_000, false);
    }
    /// Contact bounce: `n` toggles `period_us` apart from `at_ps`, ending
    /// in state `end`.
    pub fn bounce(&mut self, at_ps: u64, n: u32, period_us: u64, end: bool) {
        for i in 0..n as u64 {
            let s = if (n as u64 - i) % 2 == 1 { end } else { !end };
            self.set_at(at_ps + i * period_us * 1_000_000, s);
        }
    }
    /// Apply the state at once (before the chip runs, or from a test hook).
    pub fn apply(&mut self, io: &Io, actuated: bool) {
        if actuated != self.actuated {
            self.changes += 1;
        }
        self.actuated = actuated;
        io.drive(self.port, self.pin, Some(self.level(actuated)));
    }
}

impl Device for Switch {
    fn next_ps(&self) -> Option<u64> {
        self.plan.front().map(|p| p.0)
    }
    fn act(&mut self, io: &Io, now_ps: u64) {
        while let Some(&(t, a)) = self.plan.front() {
            if t > now_ps {
                break;
            }
            self.plan.pop_front();
            self.apply(io, a);
        }
    }
}
