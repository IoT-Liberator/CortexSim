//! Basic timers: a DesignWare timer block of eight 32-bit down counters,
//! 0x14 bytes apart (DW; SIBLING). VENDOR-PUBLIC: eight timers (product
//! page) and the lines of timers 2 to 7.
//!
//! An enabled timer starts at its load count. In user-defined mode it goes
//! back there after 0, so an interval is load + 1 ticks (INFERRED from "the
//! interrupt comes at 0"; the open drivers load the plain interval, which
//! the difference of one tick does not contradict). In free-running mode it
//! wraps to 0xFFFFFFFF. The interrupt is latched until an end-of-interrupt
//! register is read.
//!
//! Reported: PWM and its second load count, a new load count or mode while
//! running (the drivers stop the timer first), the count of a stopped
//! timer, the version word, and an unmasked interrupt of timer 0 or 1,
//! whose line is UNKNOWN. The input clock is `StartState::timer_hz`.
//!
//! New code of this repository.

use super::{narrow, NO_IRQ};
use super::clock;
use crate::peripherals::Peripheral;
use crate::system::System;

const ENABLE: u32 = 1;
const USER: u32 = 1 << 1;
const MASK: u32 = 1 << 2;

#[derive(Clone, Copy, Default)]
struct Timer {
    load: u32,
    ctrl: u32,
    /// Cycle of the enable, the count it started from.
    since: u64,
    first: u32,
    /// Zero crossings already latched.
    seen: u64,
    latched: bool,
}

impl Timer {
    fn period(&self) -> u64 {
        if self.ctrl & USER != 0 { u64::from(self.load) + 1 } else { 1 << 32 }
    }
    fn ticks(&self, sys: &System, now: u64) -> u64 {
        sys.p.soc.clocks.borrow().ticks_between(clock::TIMER, self.since, now.max(self.since))
    }
    fn count(&self, sys: &System, now: u64) -> u32 {
        let t = self.ticks(sys, now);
        let first = u64::from(self.first);
        if t <= first { (first - t) as u32 } else { (self.period() - 1 - (t - first - 1) % self.period()) as u32 }
    }
    /// Latch the interrupt if the counter reached 0 since the last call.
    fn sync(&mut self, sys: &System, now: u64) {
        if self.ctrl & ENABLE != 0 {
            let n = self.ticks(sys, now).checked_sub(u64::from(self.first)).map_or(0, |d| d / self.period() + 1);
            self.latched |= n > self.seen;
            self.seen = n;
        }
    }
    fn next(&self, sys: &System) -> Option<u64> {
        if self.ctrl & (ENABLE | MASK) != ENABLE || self.latched {
            return None;
        }
        let at = u64::from(self.first) + self.seen * self.period();
        Some(sys.p.soc.clocks.borrow().cycles_for_ticks(clock::TIMER, self.since, at))
    }
    fn status(&self) -> bool {
        self.latched && self.ctrl & MASK == 0
    }
}

pub struct Timers {
    base: u32,
    irqs: &'static [u16],
    t: [Timer; 8],
}

impl Timers {
    pub fn new(base: u32, irqs: &'static [u16]) -> Self {
        Timers { base, irqs, t: Default::default() }
    }

    fn sync(&mut self, sys: &System, now: u64) {
        self.t.iter_mut().for_each(|t| t.sync(sys, now));
    }

    fn update(&self, sys: &System) {
        for (i, t) in self.t.iter().enumerate() {
            if self.irqs[i] != NO_IRQ {
                sys.p.soc.irq_level(sys, self.irqs[i], self.base + i as u32, t.status());
            }
        }
    }

    fn bits(&self, f: impl Fn(&Timer) -> bool) -> u32 {
        self.t.iter().enumerate().fold(0, |v, (i, t)| v | u32::from(f(t)) << i)
    }
}

impl Peripheral for Timers {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let now = crate::soc::Soc::now(sys);
        self.sync(sys, now);
        let v = match (offset / 0x14, offset % 0x14) {
            (n @ 0..=7, reg) => {
                let t = &mut self.t[n as usize];
                match reg {
                    0x00 => t.load,
                    0x04 if t.ctrl & ENABLE != 0 => t.count(sys, now),
                    0x08 => t.ctrl,
                    0x0C => {
                        t.latched = false;
                        0
                    }
                    0x10 => u32::from(t.status()),
                    _ => {
                        sys.strict_unmodelled(self.base + offset, false);
                        0
                    }
                }
            }
            _ => match offset {
                0xA0 => self.bits(Timer::status),
                0xA4 => {
                    self.t.iter_mut().for_each(|t| t.latched = false);
                    0
                }
                0xA8 => self.bits(|t| t.latched),
                _ => {
                    sys.strict_unmodelled(self.base + offset, false);
                    0
                }
            },
        };
        self.update(sys);
        v
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = crate::soc::Soc::now(sys);
        self.sync(sys, now);
        let bad = || sys.strict_unmodelled(self.base + offset, true);
        let n = (offset / 0x14) as usize;
        if n >= 8 {
            return bad();
        }
        let t = &mut self.t[n];
        let on = t.ctrl & ENABLE != 0;
        match offset % 0x14 {
            0x00 if !on => t.load = v,
            0x08 => {
                let start = v & ENABLE != 0;
                if v > 7 || start && v & MASK == 0 && self.irqs[n] == NO_IRQ || on && start && (v ^ t.ctrl) & USER != 0 {
                    return bad();
                }
                t.ctrl = v;
                if start && !on {
                    (t.since, t.first, t.seen) = (now, t.load, 0);
                }
                sys.request_resched();
            }
            _ => return bad(),
        }
        self.update(sys);
    }

    fn write_sized(&mut self, sys: &System, offset: u32, size: u8, v: u32) {
        if !narrow(sys, self.base + offset, size, false) {
            self.write(sys, offset, v)
        }
    }

    fn next_event(&self, sys: &System) -> Option<u64> {
        self.t.iter().filter_map(|t| t.next(sys)).min()
    }
    fn service(&mut self, sys: &System, now: u64) {
        self.sync(sys, now);
        self.update(sys);
    }
    fn is_enabled(&self) -> bool {
        self.t.iter().any(|t| t.ctrl & ENABLE != 0)
    }
    fn reset_model(&mut self, sys: &System) {
        self.t = Default::default();
        self.update(sys);
    }
}
