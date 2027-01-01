//! GPIO ports with the F1-style control registers and the AFIO block
//! (UM ch. 8). The pin state lives in the hub's `PortState`, translated
//! from CTL0/CTL1, so the board, EXTI and the waveform log work as with the
//! other families.
//!
//! A pin in an alternate-function output mode carries the timer channel
//! that AFIO routes to it. `TimPin::af` holds the remap settings under
//! which the channel is on the pin, one bit per value of the timer's remap
//! field. Where two timers share a pin, the one that drives its channel
//! wins; two drivers at once are reported.
//!
//! The serial blocks are not tied to pins: a wrong pin mode or remap for a
//! USART, SPI or I2C goes unnoticed.

use super::Shared;
use crate::st::StHub;
use crate::st::{PortState, PORTS};
use crate::soc::{PinEvent, WaveEvent};
use crate::peripherals::Peripheral;
use crate::system::System;

/// CTL0/CTL1 out of reset: every pin a floating input.
pub const CTL_RESET: [u32; 2] = [0x4444_4444; 2];

/// The pull the debug port keeps on a pin it owns (SWJ_CFG), if it does:
/// PA13 SWDIO, PA14 SWCLK, PA15 JTDI, PB3 JTDO, PB4 NJTRST.
fn debug_pull(port: u8, pin: u8, swj: u32) -> Option<u32> {
    let (jtag, sw, rst) = match swj {
        0 => (true, true, true),
        1 => (true, true, false),
        2 => (false, true, false),
        _ => (false, false, false),
    };
    match (port, pin) {
        (0, 13) if sw => Some(1),
        (0, 14) if sw => Some(2),
        (0, 15) if jtag => Some(1),
        (1, 3) if jtag => Some(0),
        (1, 4) if rst => Some(1),
        _ => None,
    }
}

/// Remap field of `timer` (hub numbering) in PCF0.
fn remap(timer: u8, pcf0: u32) -> u32 {
    match timer {
        1 => pcf0 >> 6 & 3,
        2 => pcf0 >> 8 & 3,
        3 => pcf0 >> 10 & 3,
        4 => pcf0 >> 12 & 1,
        _ => 0,
    }
}

/// Translate the control registers of `port` into the hub's pin state.
fn derive(hub: &StHub, gd: &Shared, port: u8, s: &mut PortState) -> bool {
    let ctl = gd.ctl.borrow()[port as usize];
    let (swj, pcf0, out) = (gd.swj.get(), gd.pcf0.get(), gd.timer_out.get());
    let mut clash = false;
    (s.moder, s.otyper, s.ospeedr, s.pupdr, s.afr) = (0, 0, 0, 0, [0; 2]);
    for pin in 0..16u8 {
        let two = 2 * pin as u32;
        if let Some(pull) = debug_pull(port, pin, swj) {
            s.pupdr |= pull << two;
            continue;
        }
        let f = ctl[(pin / 8) as usize] >> (4 * (pin % 8)) & 0xF;
        let (md, cnf) = (f & 3, f >> 2);
        s.ospeedr |= md << two;
        let mode = match (md, cnf) {
            (0, 0) => 3,
            (0, c) => {
                if c == 2 {
                    // Pull-up or pull-down, chosen by OCTL.
                    s.pupdr |= if s.odr >> pin & 1 != 0 { 1 } else { 2 } << two;
                }
                0
            }
            (_, c) => {
                s.otyper |= (c & 1) << pin;
                1 + (c >> 1)
            }
        };
        s.moder |= mode << two;
        if mode == 2 {
            let mut pick = None;
            let mut drivers = 0;
            for t in hub.timer_pins.get().iter().filter(|t| t.port == port && t.pin == pin) {
                if t.af >> remap(t.timer, pcf0) & 1 != 0 {
                    let drives = out[t.timer as usize] >> t.channel & 1 != 0;
                    drivers += u32::from(drives);
                    if drives || pick.is_none() {
                        pick = Some(t.af);
                    }
                }
            }
            clash |= drivers > 1;
            s.afr[(pin / 8) as usize] |= u32::from(pick.unwrap_or(0)) << (4 * (pin % 8));
        }
    }
    clash
}

/// Pin state of a chip out of power-on reset.
pub fn init(hub: &StHub, gd: &Shared) {
    for (p, s) in hub.ports.borrow_mut().iter_mut().enumerate() {
        *s = PortState::default();
        derive(hub, gd, p as u8, s);
    }
}

/// Apply `f` to one port (or, for a routing change, re-derive all), then
/// report level and waveform changes.
pub(crate) fn change(sys: &System, only: Option<u8>, f: impl FnOnce(&mut PortState)) {
    let hub = &sys.p.st;
    let ports = match only {
        Some(p) => p..p + 1,
        None => 0..7,
    };
    let waves: Vec<_> = {
        let mut seen = [0u16; PORTS];
        hub.timer_pins
            .get()
            .iter()
            .filter(|t| ports.contains(&t.port))
            .filter(|t| {
                let s = &mut seen[t.port as usize];
                let new = *s >> t.pin & 1 == 0;
                *s |= 1 << t.pin;
                new
            })
            .map(|t| (t.port, t.pin, hub.pin_wave(t.port, t.pin)))
            .collect()
    };
    let mut levels = [(0u32, 0u32); PORTS];
    let mut clash = false;
    {
        let mut st = hub.ports.borrow_mut();
        for p in ports.clone() {
            levels[p as usize].0 = st[p as usize].idr();
        }
        if let Some(p) = only {
            f(&mut st[p as usize]);
        }
        for p in ports.clone() {
            clash |= derive(hub, &sys.p.gd, p, &mut st[p as usize]);
            levels[p as usize].1 = st[p as usize].idr();
        }
    }
    if clash {
        // Two timers drive one pin.
        sys.strict_unmodelled(0x4001_0004, true);
    }
    let now = crate::soc::Soc::now(sys);
    for (port, pin, old) in waves {
        let wave = hub.pin_wave(port, pin);
        if wave != old {
            sys.p.soc.wave_events.borrow_mut().push(WaveEvent { cycle: now, port, pin, wave });
        }
    }
    for port in ports {
        let (before, after) = levels[port as usize];
        for pin in (0..16u8).filter(|p| (before ^ after) >> p & 1 != 0) {
            let level = after >> pin & 1 != 0;
            sys.p.soc.pin_events.borrow_mut().push(PinEvent { cycle: now, port, pin, level });
            hub.pin_changed(sys, port, pin, !level, level);
        }
    }
}

/// Progress of the LOCK key sequence (write 1, 0, 1, then read 0, 1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Lock {
    Open,
    /// Writes of the sequence done, and the pin mask they carried.
    Step(u8, u32),
    Locked,
}

pub struct GpioPort {
    port: u8,
    base: u32,
    lock: Lock,
    mask: u32,
    spd: u32,
}

impl GpioPort {
    pub fn new(port: u8, base: u32) -> Self {
        GpioPort { port, base, lock: Lock::Open, mask: 0, spd: 0 }
    }

    fn ctl(&self, sys: &System, i: usize) -> u32 {
        sys.p.gd.ctl.borrow()[self.port as usize][i]
    }

    fn write_ctl(&self, sys: &System, i: usize, v: u32) {
        let old = self.ctl(sys, i);
        let mut keep = 0u32;
        for p in 0..8 {
            if self.lock == Lock::Locked && self.mask >> (8 * i + p) & 1 != 0 {
                keep |= 0xF << (4 * p);
            }
            if v >> (4 * p) & 0xF == 0xC {
                // Input mode with the reserved configuration 11.
                sys.strict_unmodelled(self.base + 4 * i as u32, true);
            }
        }
        sys.p.gd.ctl.borrow_mut()[self.port as usize][i] = old & keep | v & !keep;
        change(sys, Some(self.port), |_| {});
    }

    fn octl(&self, sys: &System, f: impl FnOnce(u32) -> u32) {
        change(sys, Some(self.port), |s| s.odr = f(s.odr) & 0xFFFF);
    }
}

impl Peripheral for GpioPort {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let st = sys.p.st.ports.borrow()[self.port as usize];
        match offset {
            0x00 => self.ctl(sys, 0),
            0x04 => self.ctl(sys, 1),
            0x08 => st.idr(),
            0x0C => st.odr,
            0x18 => {
                match self.lock {
                    Lock::Step(3, m) => {
                        // First read of the sequence: LKK still 0.
                        self.lock = Lock::Step(4, m);
                        return m;
                    }
                    Lock::Step(4, m) => {
                        self.lock = Lock::Locked;
                        self.mask = m;
                    }
                    Lock::Step(..) => self.lock = Lock::Open,
                    _ => {}
                }
                self.mask | u32::from(self.lock == Lock::Locked) << 16
            }
            0x3C => self.spd,
            _ => {
                // BOP and BC are write-only.
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        match offset {
            0x00 | 0x04 => self.write_ctl(sys, offset as usize / 4, v),
            0x0C => self.octl(sys, |_| v),
            // Setting has priority over clearing.
            0x10 => self.octl(sys, |o| o & !(v >> 16) | v),
            0x14 => self.octl(sys, |o| o & !v),
            0x18 => {
                let (key, m) = (v >> 16 & 1, v & 0xFFFF);
                self.lock = match (self.lock, key) {
                    (Lock::Locked, _) => Lock::Locked,
                    (Lock::Step(1, n), 0) if n == m => Lock::Step(2, m),
                    (Lock::Step(2, n), 1) if n == m => Lock::Step(3, m),
                    (_, 1) => Lock::Step(1, m),
                    _ => Lock::Open,
                };
                if self.lock != Lock::Locked {
                    self.mask = m;
                }
            }
            0x3C => self.spd = v & 0xFFFF,
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }

    fn reset_model(&mut self, sys: &System) {
        *self = GpioPort::new(self.port, self.base);
        sys.p.gd.ctl.borrow_mut()[self.port as usize] = CTL_RESET;
        change(sys, Some(self.port), |s| s.odr = 0);
    }
}

pub struct Afio {
    base: u32,
    ec: u32,
    pcf1: u32,
    cps: u32,
}

impl Afio {
    pub fn new(base: u32) -> Self {
        Afio { base, ec: 0, pcf1: 0, cps: 0 }
    }
}

impl Peripheral for Afio {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => self.ec,
            // SWJ_CFG is write-only: it reads 0 here.
            0x04 => sys.p.gd.pcf0.get(),
            0x08..=0x14 => sys.p.st.exticr.borrow()[(offset as usize - 8) / 4],
            0x1C => self.pcf1,
            // The compensation cell is ready at once.
            0x20 => self.cps | self.cps << 8,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let report = || sys.strict_unmodelled(self.base + offset, true);
        match offset {
            0x00 => {
                if v != 0 {
                    report(); // EVENTOUT on a pin
                }
                self.ec = v & 0xFF;
            }
            0x04 => {
                // TIMER4 channel 3 to IRC40K (input capture), ADC external
                // trigger remaps, and bits the HD parts do not have.
                if v & 0xE0FF_0000 != 0 {
                    report();
                }
                let gd = &sys.p.gd;
                gd.pcf0.set(v & 0x10FF_FFFF);
                let swj = v >> 24 & 7;
                // Other codes have no effect.
                if matches!(swj, 0 | 1 | 2 | 4) {
                    gd.swj.set(swj);
                }
                change(sys, None, |_| {});
            }
            0x08..=0x14 => {
                if v & !0xFFFF != 0 || (0..4).any(|i| v >> (4 * i) & 0xF > 6) {
                    report();
                }
                sys.p.st.exticr.borrow_mut()[(offset as usize - 8) / 4] = v & 0xFFFF;
            }
            0x1C => {
                // Timers 8-13, EXMC_NADV, CTC: nothing modelled uses them.
                if v != 0 {
                    report();
                }
                self.pcf1 = v & 0x1FE0;
            }
            0x20 => self.cps = v & 1,
            _ => report(),
        }
    }

    fn reset_model(&mut self, sys: &System) {
        *self = Afio::new(self.base);
        *sys.p.st.exticr.borrow_mut() = [0; 4];
        sys.p.gd.pcf0.set(0);
        sys.p.gd.swj.set(0);
        change(sys, None, |_| {});
    }
}
