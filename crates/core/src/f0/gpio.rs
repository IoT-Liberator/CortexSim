//! STM32F0 GPIO (RM0360 §8.4): the F4 port plus BRR at 0x28, the LCKR key
//! sequence, F0 reset values, and byte lanes. LCKR and AFRL/AFRH exist on
//! ports A and B only on the F030x8.

use crate::f4::gpio::GpioPort;
use crate::st::PortState;
use crate::peripherals::Peripheral;
use crate::system::System;

/// Reset values (§8.4.1-8.4.4): PA13/PA14 are the debug pins.
pub fn reset_state(port: u8) -> PortState {
    let mut s = PortState::default();
    if port == 0 {
        s.moder = 0x2800_0000;
        s.ospeedr = 0x0C00_0000;
        s.pupdr = 0x2400_0000;
    }
    s
}

pub struct Gpio {
    port: u8,
    base: u32,
    inner: GpioPort,
    /// LCKR key: writes seen of the 1-0-1 sequence, and the pin mask.
    key: (u8, u32),
}

impl Gpio {
    pub fn new(port: u8, base: u32) -> Self {
        Gpio { port, base, inner: GpioPort::new(port, base), key: (0, 0) }
    }
    fn exists(&self, offset: u32) -> bool {
        self.port < 2 || !matches!(offset, 0x1C..=0x24)
    }
}

impl Peripheral for Gpio {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        if offset > 0x24 || !self.exists(offset) {
            // BRR is write-only.
            sys.strict_unmodelled(self.base + offset, false);
            return 0;
        }
        if offset == 0x1C {
            if self.key.0 == 3 {
                // The read after 1-0-1 completes the lock.
                let lckr = 1 << 16 | self.key.1;
                self.inner.change(sys, |s| s.lckr = lckr);
            }
            let locked = self.inner.read(sys, 0x1C);
            let k = self.key;
            self.key.0 = 0;
            return if locked >> 16 != 0 { locked } else { k.1 };
        }
        self.inner.read(sys, offset)
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        if offset > 0x28 || !self.exists(offset) {
            return sys.strict_unmodelled(self.base + offset, true);
        }
        match offset {
            0x1C => {
                let (kbit, pins) = (v >> 16 & 1, v & 0xFFFF);
                self.key = match (self.key, kbit) {
                    ((1, p), 0) if p == pins => (2, p),
                    ((2, p), 1) if p == pins => (3, p),
                    (_, 1) => (1, pins),
                    _ => (0, pins),
                };
            }
            0x28 => self.inner.change(sys, |s| s.odr &= !v),
            _ => self.inner.write(sys, offset, v),
        }
    }

    fn write_sized(&mut self, sys: &System, offset: u32, size: u8, v: u32) {
        let (word, shift) = (offset & !3, 8 * (offset & 3));
        let lane = if size == 1 { 0xFFu32 } else { 0xFFFF } << shift;
        let new = v << shift & lane;
        match word {
            0x18 | 0x28 => self.write(sys, word, new),
            // The key sequence needs words.
            0x1C => sys.strict_unmodelled(self.base + offset, true),
            0x00..=0x24 => {
                let old = self.read(sys, word);
                self.write(sys, word, old & !lane | new)
            }
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }

    fn reset_model(&mut self, sys: &System) {
        self.key = (0, 0);
        let port = self.port;
        self.inner.change(sys, |s| {
            *s = PortState { ext_level: s.ext_level, ext_mask: s.ext_mask, ..reset_state(port) };
        });
    }
}

#[cfg(test)]
mod tests {
    use crate::f0::testkit::*;

    const A: u32 = 0x4800_0000;
    const C: u32 = 0x4800_0800;

    #[test]
    fn outputs_set_and_reset_in_every_width() {
        let m = clocked();
        assert_eq!((r(&m, A), r(&m, A + 8), r(&m, A + 0xC)), (0x2800_0000, 0x0C00_0000, 0x2400_0000));
        w(&m, A, 0x2800_0005);
        w(&m, A + 0x18, 3);
        assert_eq!(r(&m, A + 0x10) & 3, 3);
        w(&m, A + 0x28, 1);
        assert_eq!(r(&m, A + 0x14), 2);
        m.sys.p.write(&m.sys, A + 0x1A, 2, 2); // BSRR reset half
        assert_eq!(r(&m, A + 0x14), 0);
        m.sys.p.write(&m.sys, A + 0x15, 1, 0x80); // ODR byte 1
        assert_eq!(r(&m, A + 0x14), 0x8000);
        assert_eq!(m.sys.p.soc.pin_events.borrow().len(), 4, "PA0 and PA1 up and down");
        assert_clean(&m);
    }

    #[test]
    fn the_lock_needs_the_whole_sequence() {
        let m = clocked();
        w(&m, A + 0x1C, 1 << 16 | 1);
        w(&m, A + 0x1C, 1);
        assert_eq!(r(&m, A + 0x1C) >> 16, 0, "read too early");
        w(&m, A, 0x2800_0001);
        for v in [1 << 16 | 1, 1, 1 << 16 | 1] {
            w(&m, A + 0x1C, v);
        }
        assert_eq!(r(&m, A + 0x1C), 1 << 16 | 1);
        w(&m, A, 0x2800_000A);
        assert_eq!(r(&m, A), 0x2800_0009, "PA0 locked, PA1 free");
        assert_clean(&m);
    }

    #[test]
    fn ports_without_alternate_functions_report_them() {
        let m = clocked();
        w(&m, C + 0x20, 1);
        r(&m, C + 0x1C);
        r(&m, A + 0x28);
        assert_eq!(errors(&m), [C + 0x20, C + 0x1C, A + 0x28]);
    }
}
