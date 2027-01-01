//! GPIO: a DesignWare block with one 32-bit port (DW; SIBLING). Bit n is
//! GPIO n, not a pad: which pad carries it is chosen in the pin multiplexer,
//! which has no model (F2). An input nothing drives reads 0, since pulls
//! belong to the pads.
//!
//! Modelled: data, direction, level and edge interrupts with polarity,
//! both-edge mode, mask, raw status, end of interrupt. Reported: hardware
//! control of pins, debounce (its clock is UNKNOWN), version and
//! configuration words.
//!
//! New code of this repository.

use super::narrow;
use crate::soc::PinEvent;
use crate::peripherals::Peripheral;
use crate::system::System;

/// Registers and outside levels, a bit per GPIO. Reset values of 0 are
/// INFERRED (the usual configuration of the block).
#[derive(Clone, Copy, Debug, Default)]
pub struct State {
    dr: u32,
    ddr: u32,
    inten: u32,
    mask: u32,
    edge: u32,
    polarity: u32,
    both: u32,
    sync: u32,
    latched: u32,
    ext_level: u32,
    ext_mask: u32,
}

impl State {
    /// Levels of all pins: outputs as written, inputs as driven.
    pub fn levels(&self) -> u32 {
        self.dr & self.ddr | self.ext_level & self.ext_mask & !self.ddr
    }
    /// Pins that are outputs.
    pub fn outputs(&self) -> u32 {
        self.ddr
    }
    fn raw(&self) -> u32 {
        let edge = self.edge | self.both;
        let active = !(self.levels() ^ self.polarity);
        (self.latched & edge | active & !edge) & self.inten & !self.ddr
    }
}

/// Index of the interrupt line of GPIO `n` in the table 30, 29, 27, 26, 9,
/// 10. VENDOR-PUBLIC (SDK User Guide v1.1, 7.2): GPIO 4 and 5 have lines of
/// their own, the others share one per remainder of n / 4.
fn line(n: u32) -> usize {
    match n {
        4 | 5 => n as usize,
        _ => (n % 4) as usize,
    }
}

/// Interrupt number of GPIO `n`.
pub fn irq_of(n: u32) -> u16 {
    crate::chip::RTL8762CMF.find("GPIO").unwrap().irqs[line(n)]
}

impl super::Shared {
    /// Drive GPIO `n` from outside, or let go of it. There are 32: another
    /// number is warned of and ignored.
    pub fn drive(&self, sys: &System, n: u32, level: Option<bool>) {
        let Some(bit) = 1u32.checked_shl(n) else {
            crate::console_warn(&format!("RTL8762C has no GPIO {n}: not driven"));
            return;
        };
        self.change(sys, |s| {
            s.ext_mask = if level.is_some() { s.ext_mask | bit } else { s.ext_mask & !bit };
            s.ext_level = if level == Some(true) { s.ext_level | bit } else { s.ext_level & !bit };
        });
    }

    /// Pins driven from outside, with their levels.
    pub fn driven(&self) -> Vec<(u32, bool)> {
        let g = self.gpio.borrow();
        (0..32).filter(|n| g.ext_mask >> n & 1 != 0).map(|n| (n, g.ext_level >> n & 1 != 0)).collect()
    }

    /// False for a number that is no GPIO.
    pub fn level(&self, n: u32) -> bool {
        self.gpio.borrow().levels().checked_shr(n).is_some_and(|l| l & 1 != 0)
    }

    /// Change pins or registers, then latch edges, report output changes
    /// and set the interrupt lines.
    fn change(&self, sys: &System, f: impl FnOnce(&mut State)) {
        let mut g = self.gpio.borrow_mut();
        let old = *g;
        f(&mut g);
        let (a, b) = (old.levels(), g.levels());
        let hit = (b & !a & (g.polarity | g.both)) | (a & !b & (!g.polarity | g.both));
        // Only a change outside makes an edge on an input.
        g.latched |= hit & (g.edge | g.both) & g.inten & !g.ddr & !old.ddr;
        g.latched &= g.inten;
        let shown = |s: &State| (s.levels() & s.ddr, s.ddr);
        let ((l0, o0), (l1, o1)) = (shown(&old), shown(&g));
        let news = ((l0 ^ l1) | (o1 & !o0)) & o1;
        for n in (0..32).filter(|n| news >> n & 1 != 0) {
            sys.p.soc.pin_events.borrow_mut().push(PinEvent { cycle: crate::soc::Soc::now(sys), port: 0, pin: n, level: l1 >> n & 1 != 0 });
        }
        let status = g.raw() & !g.mask;
        drop(g);
        let d = crate::chip::RTL8762CMF.find("GPIO").unwrap();
        for (i, irq) in d.irqs.iter().enumerate() {
            let up = (0..32).any(|n| status >> n & 1 != 0 && line(n) == i);
            sys.p.soc.irq_level(sys, *irq, d.base, up);
        }
    }
}

pub struct Gpio {
    base: u32,
}

impl Gpio {
    pub fn new(base: u32) -> Self {
        Gpio { base }
    }
}

impl Peripheral for Gpio {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let g = sys.p.rtl.gpio.borrow();
        match offset {
            0x00 => g.dr,
            0x04 => g.ddr,
            0x08 | 0x48 => 0, // only 0 is accepted
            0x30 => g.inten,
            0x34 => g.mask,
            0x38 => g.edge,
            0x3C => g.polarity,
            0x40 => g.raw() & !g.mask,
            0x44 => g.raw(),
            0x50 => g.levels(),
            0x60 => g.sync,
            0x68 => g.both,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let s = &sys.p.rtl;
        match offset {
            0x00 => s.change(sys, |g| g.dr = v),
            0x04 => s.change(sys, |g| g.ddr = v),
            0x08 | 0x48 if v == 0 => {}
            0x30 => s.change(sys, |g| g.inten = v),
            0x34 => s.change(sys, |g| g.mask = v),
            0x38 => s.change(sys, |g| g.edge = v),
            0x3C => s.change(sys, |g| g.polarity = v),
            0x4C => s.change(sys, |g| g.latched &= !v),
            0x60 if v < 2 => s.change(sys, |g| g.sync = v),
            0x68 => s.change(sys, |g| g.both = v),
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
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
        sys.p.rtl.change(sys, |g| *g = State { ext_level: g.ext_level, ext_mask: g.ext_mask, ..State::default() });
    }
}
