//! STM32F4/F0 GPIO port (RM0402 §7.4): MODER, OTYPER, OSPEEDR, PUPDR, IDR,
//! ODR, BSRR, LCKR, AFRL/AFRH. The pin state lives in the hub, so the board
//! can drive inputs and observe outputs while the bus is busy. Output level
//! changes are logged as pin events and seen by EXTI.

use super::{F4Hub, PinEvent, PortState, Wave, WaveEvent};
use crate::peripherals::Peripheral;
use crate::system::System;

pub struct GpioPort {
    pub port: u8,
    base: u32,
}

/// Reset values of MODER/OSPEEDR/PUPDR for ports A and B (debug pins).
pub fn reset_state(port: u8) -> PortState {
    let mut s = PortState::default();
    match port {
        0 => {
            s.moder = 0xA800_0000;
            s.ospeedr = 0x0C00_0000;
            s.pupdr = 0x6400_0000;
        }
        1 => {
            s.moder = 0x0000_0280;
            s.ospeedr = 0x0000_00C0;
            s.pupdr = 0x0000_0100;
        }
        _ => {}
    }
    s
}

impl GpioPort {
    pub fn new(port: u8, base: u32) -> Self {
        GpioPort { port, base }
    }

    /// Apply `f` to the port state; report level changes (pin events,
    /// EXTI edges).
    fn change(&self, sys: &System, f: impl FnOnce(&mut PortState)) {
        let hub: &F4Hub = &sys.p.f4;
        let tpins: Vec<(u8, Wave)> = hub
            .timer_pins
            .get()
            .iter()
            .filter(|t| t.port == self.port)
            // Pins that only carry a complementary output, ETR or BKIN count
            // as timer pins while they are routed there.
            .filter(|t| t.channel < 4 || hub.pin_timer(self.port, t.pin).is_some())
            .map(|t| (t.pin, hub.pin_wave(self.port, t.pin)))
            .collect();
        let (before, after) = {
            let mut ports = hub.ports.borrow_mut();
            let st = &mut ports[self.port as usize];
            let before = st.idr();
            f(st);
            (before, st.idr())
        };
        let now = F4Hub::now(sys);
        let mut seen = 0u32;
        for (pin, old) in tpins {
            if seen & (1 << pin) != 0 {
                continue;
            }
            seen |= 1 << pin;
            let new = hub.pin_wave(self.port, pin);
            if new != old {
                hub.wave_events.borrow_mut().push(WaveEvent { cycle: now, port: self.port, pin, wave: new });
            }
        }
        let diff = before ^ after;
        if diff == 0 {
            return;
        }
        for pin in 0..16u8 {
            if diff & (1 << pin) != 0 {
                let level = after & (1 << pin) != 0;
                hub.pin_events.borrow_mut().push(PinEvent { cycle: now, port: self.port, pin, level });
                hub.pin_changed(sys, self.port, pin, !level, level);
            }
        }
    }
}

impl Peripheral for GpioPort {
    fn peek(&self, _offset: u32) -> Option<u32> {
        None
    }

    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let ports = sys.p.f4.ports.borrow();
        let s = &ports[self.port as usize];
        match offset {
            0x00 => s.moder,
            0x04 => s.otyper,
            0x08 => s.ospeedr,
            0x0C => s.pupdr,
            0x10 => s.idr(),
            0x14 => s.odr,
            0x18 => 0,
            0x1C => s.lckr,
            0x20 => s.afr[0],
            0x24 => s.afr[1],
            _ => {
                drop(ports);
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let locked = sys.p.f4.ports.borrow()[self.port as usize].lckr & (1 << 16) != 0;
        let lck = if locked { sys.p.f4.ports.borrow()[self.port as usize].lckr & 0xFFFF } else { 0 };
        // Locked pins keep their configuration (RM0402 §7.4.8).
        let keep2 = |old: u32, new: u32| {
            let mut m = 0u32;
            for p in 0..16 {
                if lck & (1 << p) != 0 {
                    m |= 3 << (2 * p);
                }
            }
            (old & m) | (new & !m)
        };
        match offset {
            0x00 => self.change(sys, |s| s.moder = keep2(s.moder, v)),
            0x04 => self.change(sys, |s| s.otyper = (s.otyper & lck) | (v & 0xFFFF & !lck)),
            0x08 => self.change(sys, |s| s.ospeedr = keep2(s.ospeedr, v)),
            0x0C => self.change(sys, |s| s.pupdr = keep2(s.pupdr, v)),
            0x10 => sys.strict_unmodelled(self.base + offset, true),
            0x14 => self.change(sys, |s| s.odr = v & 0xFFFF),
            0x18 => self.change(sys, |s| {
                // Set has priority over reset.
                s.odr = (s.odr & !(v >> 16)) | (v & 0xFFFF);
                s.odr &= 0xFFFF;
            }),
            0x1C => {
                // LCKK write sequence 1,0,1 then a read locks; modelled as a
                // direct lock on the final write of the sequence.
                let mut ports = sys.p.f4.ports.borrow_mut();
                let s = &mut ports[self.port as usize];
                if s.lckr & (1 << 16) == 0 {
                    s.lckr = v & 0x1_FFFF;
                }
            }
            0x20 => self.change(sys, |s| s.afr[0] = v),
            0x24 => self.change(sys, |s| s.afr[1] = v),
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }

    fn write_sized(&mut self, sys: &System, offset: u32, size: u8, value: u32) {
        let woff = offset & !3;
        if size == 4 && offset & 3 == 0 {
            return self.write(sys, offset, value);
        }
        let shift = 8 * (offset & 3);
        let mask = if size == 1 { 0xFF } else { 0xFFFF };
        let lane = mask << shift;
        if woff == 0x18 {
            // BSRR halves are independent: a halfword write to the upper
            // half resets pins without setting any.
            return self.write(sys, 0x18, (value << shift) & lane);
        }
        let cur = {
            let ports = sys.p.f4.ports.borrow();
            let s = &ports[self.port as usize];
            match woff {
                0x00 => s.moder, 0x04 => s.otyper, 0x08 => s.ospeedr, 0x0C => s.pupdr,
                0x14 => s.odr, 0x1C => s.lckr, 0x20 => s.afr[0], 0x24 => s.afr[1],
                _ => 0,
            }
        };
        self.write(sys, woff, (cur & !lane) | ((value << shift) & lane));
    }

    fn reset_model(&mut self, sys: &System) {
        self.change(sys, |s| {
            let ext = (s.ext_level, s.ext_mask);
            *s = reset_state(self.port);
            s.ext_level = ext.0;
            s.ext_mask = ext.1;
        });
    }
}
