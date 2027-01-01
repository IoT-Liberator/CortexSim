//! EXTI of the STM32F1/F4 layout (RM0402 §10.3). The state lives in the
//! hub; GPIO level changes raise lines through `StHub::pin_changed`.

use crate::peripherals::Peripheral;
use crate::system::System;

pub struct Exti {
    base: u32,
    lines: u8,
}

impl Exti {
    pub fn new(base: u32, lines: u8) -> Self {
        Exti { base, lines }
    }
    /// Lines 19 and 20 are reserved on the F412 (RM0402 §10.3).
    fn mask(&self) -> u32 {
        ((1u32 << self.lines) - 1) & !(3 << 19)
    }
}

impl Peripheral for Exti {
    fn schedules(&self) -> bool {
        false
    }
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let e = sys.p.st.exti.borrow();
        match offset {
            0x00 => e.imr,
            0x04 => e.emr,
            0x08 => e.rtsr,
            0x0C => e.ftsr,
            0x10 => e.swier,
            0x14 => e.pr,
            _ => {
                drop(e);
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let m = self.mask();
        let hub = &sys.p.st;
        match offset {
            0x00 => {
                let pend = {
                    let mut e = hub.exti.borrow_mut();
                    e.imr = v & m;
                    e.pr & e.imr
                };
                // Unmasking a pending line raises its interrupt.
                for l in 0..self.lines as usize {
                    if pend & (1 << l) != 0 && hub.exti_irq[l] != 0xFFFF {
                        sys.p.nvic.borrow_mut().set_intr_pending(hub.exti_irq[l] as i32);
                    }
                }
            }
            0x04 => {
                hub.exti.borrow_mut().emr = v & m;
            }
            0x08 => hub.exti.borrow_mut().rtsr = v & m,
            0x0C => hub.exti.borrow_mut().ftsr = v & m,
            0x10 => {
                // A 0 -> 1 change is an edge on the unmasked lines; the bit
                // stays until PR is cleared.
                let raise = {
                    let mut e = hub.exti.borrow_mut();
                    let new = v & m & !e.swier;
                    e.swier |= new;
                    new & (e.imr | e.emr)
                };
                for l in 0..self.lines {
                    if raise & (1 << l) != 0 {
                        hub.exti_raise(sys, l);
                    }
                }
            }
            0x14 => {
                let mut e = hub.exti.borrow_mut();
                e.pr &= !(v & m);
                e.swier &= !(v & m);
            }
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }

    fn reset_model(&mut self, sys: &System) {
        *sys.p.st.exti.borrow_mut() = Default::default();
    }
}
