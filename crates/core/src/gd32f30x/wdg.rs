//! Free watchdog (UM 14.1, clocked by IRC40K) and window watchdog (UM
//! 14.2, clocked by PCLK1). Both request a chip reset through the hub; the
//! board or test carries it out with the RSTSCK flag of the cause.

use super::{cycle_at, now_ps, rcu::IRC40K_HZ, PS};
use crate::st::Domain;
use crate::peripherals::Peripheral;
use crate::system::System;

pub struct Fwdgt {
    base: u32,
    unlocked: bool,
    psc: u32,
    rld: u32,
    expires: Option<u128>,
    /// Time PUD and RUD clear: some IRC40K periods after the write, or
    /// after the oscillator starts (None: waiting for it).
    busy: [Option<Option<u128>>; 2],
}

/// IRC40K periods a prescaler or reload update takes [INFERRED from the
/// STM32F1 reference manual: up to five].
const UPDATE_TICKS: u128 = 5;

impl Fwdgt {
    pub fn new(base: u32) -> Self {
        Fwdgt { base, unlocked: false, psc: 0, rld: 0xFFF, expires: None, busy: [None; 2] }
    }

    fn reload(&mut self, sys: &System) {
        let ticks = (4u128 << self.psc.min(6)) * (self.rld as u128 + 1);
        self.expires = Some(now_ps(sys) + ticks * PS / IRC40K_HZ as u128);
        sys.request_resched();
    }

    fn sync(&mut self, sys: &System) {
        let now = now_ps(sys);
        for b in &mut self.busy {
            match b {
                Some(None) if sys.p.gd.irc40k.get() => {
                    *b = Some(Some(now + UPDATE_TICKS * PS / IRC40K_HZ as u128));
                }
                Some(Some(t)) if now >= *t => *b = None,
                _ => {}
            }
        }
    }
}

impl Peripheral for Fwdgt {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.sync(sys);
        match offset {
            0x04 => self.psc,
            0x08 => self.rld,
            0x0C => u32::from(self.busy[0].is_some()) | u32::from(self.busy[1].is_some()) << 1,
            _ => {
                // CTL is write-only.
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        match offset {
            0x00 => {
                self.unlocked = v & 0xFFFF == 0x5555;
                match v & 0xFFFF {
                    0xAAAA if self.expires.is_some() => self.reload(sys),
                    0xCCCC => {
                        // Starting the watchdog switches IRC40K on.
                        sys.p.gd.fwdgt_on.set(true);
                        sys.p.gd.irc40k.set(true);
                        self.reload(sys);
                    }
                    _ => {}
                }
            }
            0x04 if self.unlocked => {
                self.psc = v & 7;
                self.busy[0] = Some(None);
            }
            0x08 if self.unlocked => {
                self.rld = v & 0xFFF;
                self.busy[1] = Some(None);
            }
            0x04 | 0x08 => {} // write-protected
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
        self.sync(sys);
    }

    fn next_event(&self, sys: &System) -> Option<u64> {
        self.expires.map(|t| cycle_at(sys, t))
    }

    fn service(&mut self, sys: &System, _now: u64) {
        if self.expires.is_some_and(|t| now_ps(sys) >= t) {
            self.expires = None;
            sys.p.soc.reset_request.set(Some("FWDGT"));
        }
    }

    fn reset_model(&mut self, sys: &System) {
        *self = Fwdgt::new(self.base);
        sys.p.gd.fwdgt_on.set(false);
    }
}

const WDGTEN: u32 = 1 << 7;

pub struct Wwdgt {
    base: u32,
    irq: u16,
    on: bool,
    cfg: u32,
    ewif: bool,
    /// EWIF was raised for the present load of the counter.
    warned: bool,
    /// Counter value at cycle `at`.
    cnt: u32,
    at: u64,
}

impl Wwdgt {
    pub fn new(base: u32, irq: u16) -> Self {
        Wwdgt { base, irq, on: false, cfg: 0x7F, ewif: false, warned: false, cnt: 0x7F, at: 0 }
    }

    fn period(&self) -> u64 {
        4096 << (self.cfg >> 7 & 3)
    }

    /// Cycle the counter has gone down by `n`.
    fn after(&self, sys: &System, n: u32) -> u64 {
        sys.p.soc.clocks.borrow().cycles_for_ticks(Domain::Pclk1, self.at, n as u64 * self.period())
    }

    fn value(&self, sys: &System) -> u32 {
        if !self.on {
            return self.cnt;
        }
        let t = sys.p.soc.clocks.borrow().ticks_between(Domain::Pclk1, self.at, crate::soc::Soc::now(sys));
        self.cnt.saturating_sub((t / self.period()) as u32)
    }

    fn sync(&mut self, sys: &System) {
        let v = self.value(sys);
        if self.on && v <= 0x40 && !self.warned {
            self.warned = true;
            self.ewif = true;
        }
        if self.on && v < 0x40 {
            self.on = false;
            sys.p.soc.reset_request.set(Some("WWDGT"));
        }
        sys.p.soc.irq_level(sys, self.irq, self.base, self.ewif && self.cfg & (1 << 9) != 0);
    }
}

impl Peripheral for Wwdgt {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.sync(sys);
        match offset {
            0x00 => self.value(sys) & 0x7F | if self.on { WDGTEN } else { 0 },
            0x04 => self.cfg,
            0x08 => u32::from(self.ewif),
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        self.sync(sys);
        match offset {
            0x00 => {
                let early = self.on && self.value(sys) > self.cfg & 0x7F;
                // Once on it stays on until a reset.
                self.on |= v & WDGTEN != 0;
                self.cnt = v & 0x7F;
                self.warned = false;
                self.at = crate::soc::Soc::now(sys);
                if self.on && (early || self.cnt < 0x40) {
                    // Refreshed above the window, or below 0x40.
                    self.on = false;
                    sys.p.soc.reset_request.set(Some("WWDGT"));
                }
            }
            0x04 => {
                self.cnt = self.value(sys);
                self.at = crate::soc::Soc::now(sys);
                // EWIE can only be cleared by a reset.
                self.cfg = v & 0x3FF | self.cfg & (1 << 9);
            }
            0x08 => self.ewif &= v & 1 != 0,
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
        self.sync(sys);
        sys.request_resched();
    }

    fn next_event(&self, sys: &System) -> Option<u64> {
        if !self.on {
            return None;
        }
        // 0x40 (early wake-up), then the step below it (reset).
        // By what has been serviced, not by the time: the scheduler asks
        // again when the event is due.
        Some(self.after(sys, self.cnt - if self.warned { 0x3F } else { 0x40 }))
    }

    fn service(&mut self, sys: &System, _now: u64) {
        self.sync(sys);
    }

    fn reset_model(&mut self, sys: &System) {
        *self = Wwdgt::new(self.base, self.irq);
        self.sync(sys);
    }

    fn is_enabled(&self) -> bool {
        self.on
    }
}
