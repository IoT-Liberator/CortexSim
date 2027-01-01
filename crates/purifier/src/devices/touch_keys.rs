//! Touch key controller of the Elite (I2C 0x15): register 0x22 holds the
//! touched keys in its low nibble, and an interrupt line falls at every
//! change of them, a touch or a release. The part is not identified, so
//! all of this is INFERRED:
//!
//! - the line stays low until the status is read;
//! - the other registers read back what was written, 0 before;
//! - the register number counts up with every byte.

use super::{Device, Io};
use cortexsim_core::f4::I2cDevice;
use cortexsim_core::soc::Context;
use std::collections::VecDeque;

pub const ADDRESS: u8 = 0x15;
const STATUS: u8 = 0x22;

pub struct TouchKeys {
    pub irq: (u8, u8),
    /// Keys touched now (bit per key).
    pub keys: u8,
    regs: [u8; 256],
    register: u8,
    /// The next byte written is a register number.
    addressed: bool,
    plan: VecDeque<(u64, u8)>,
    pub status_reads: u64,
}

impl TouchKeys {
    pub fn new(irq: (u8, u8)) -> Self {
        TouchKeys { irq, keys: 0, regs: [0; 256], register: 0, addressed: false, plan: VecDeque::new(), status_reads: 0 }
    }
    /// The keys touched from `at_ps` on.
    pub fn set_at(&mut self, at_ps: u64, keys: u8) {
        self.plan.push_back((at_ps, keys & 0xF));
        self.plan.make_contiguous().sort_by_key(|p| p.0);
    }
}

impl I2cDevice for TouchKeys {
    fn start(&mut self, _ctx: &dyn Context, read: bool) -> bool {
        if !read {
            self.addressed = false;
        }
        true
    }
    fn write(&mut self, _ctx: &dyn Context, byte: u8) -> bool {
        if !self.addressed {
            self.register = byte;
            self.addressed = true;
        } else {
            self.regs[self.register as usize] = byte;
            self.register = self.register.wrapping_add(1);
        }
        true
    }
    fn read(&mut self, ctx: &dyn Context) -> u8 {
        let r = self.register;
        self.register = r.wrapping_add(1);
        if r != STATUS {
            return self.regs[r as usize];
        }
        self.status_reads += 1;
        ctx.drive_pin(self.irq.0, self.irq.1, Some(true));
        self.keys
    }
}

impl Device for TouchKeys {
    fn next_ps(&self) -> Option<u64> {
        self.plan.front().map(|p| p.0)
    }
    fn act(&mut self, io: &Io, now_ps: u64) {
        while self.plan.front().is_some_and(|p| p.0 <= now_ps) {
            let keys = self.plan.pop_front().unwrap().1;
            if keys != self.keys {
                self.keys = keys;
                io.drive(self.irq.0, self.irq.1, Some(false));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cortexsim_core::system::System;
    use cortexsim_core::mcu::Mcu;

    fn read(t: &mut TouchKeys, sys: &System, register: u8, n: usize) -> Vec<u8> {
        t.start(sys, false);
        t.write(sys, register);
        t.start(sys, true);
        (0..n).map(|_| t.read(sys)).collect()
    }

    #[test]
    fn registers_read_back_and_count_up() {
        let m = Mcu::new(&cortexsim_core::chip::STM32F412RE);
        let mut t = TouchKeys::new((0, 10));
        t.start(&m.sys, false);
        for b in [0x18, 1, 2, 3] {
            t.write(&m.sys, b);
        }
        assert_eq!(read(&mut t, &m.sys, 0x18, 4), [1, 2, 3, 0]);
        assert_eq!(read(&mut t, &m.sys, 0x19, 1), [2]);
        assert_eq!(t.status_reads, 0);
    }

    #[test]
    fn the_line_falls_at_a_touch_and_at_its_release() {
        let m = Mcu::new(&cortexsim_core::chip::STM32F412RE);
        let (sys, io) = (&m.sys, Io::new(&m.sys));
        let mut t = TouchKeys::new((0, 10));
        io.drive(0, 10, Some(true));
        for (at, keys) in [(10, 4), (20, 0)] {
            t.set_at(at, keys);
            t.act(&io, at);
            assert!(!io.level(0, 10), "no signal for {keys}");
            assert_eq!(read(&mut t, sys, STATUS, 1), [keys]);
            assert!(io.level(0, 10), "the status read does not release the line");
        }
        // No change, no signal.
        t.set_at(30, 0);
        t.act(&io, 30);
        assert!(io.level(0, 10));
    }
}
