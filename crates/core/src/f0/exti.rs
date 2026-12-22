//! STM32F0 EXTI (RM0360 §11.3) and SYSCFG (§9.1). Line state lives in the
//! hub; GPIO and RTC edges arrive through `F4Hub::pin_changed` and
//! `exti_internal_edge`, which also pulse the event output that wakes WFE.
//! Lines with an edge detector on the F030x8: 0-15, 17 (RTC alarm) and 19
//! (tamper and time stamp).

use crate::peripherals::Peripheral;
use crate::system::System;

const LINES: u32 = 0x000A_FFFF;
/// Internal lines whose mask bit resets to 1 (§11.3.1); they are direct
/// lines of peripherals and have no edge or pending bits.
pub const IMR_RESET: u32 = 0x0F94_0000;

pub struct Exti {
    base: u32,
    swier: u32,
}

impl Exti {
    pub fn new(base: u32) -> Self {
        Exti { base, swier: 0 }
    }
    fn raise(&self, sys: &System) {
        let hub = &sys.p.f4;
        let e = *hub.exti.borrow();
        for l in 0..20 {
            if e.pr & e.imr & 1 << l != 0 && hub.exti_irq[l] != 0xFFFF {
                sys.p.nvic.borrow_mut().set_intr_pending(hub.exti_irq[l] as i32);
            }
        }
    }
}

/// Whether an EXTI line still asserts interrupt `irq` (level output).
pub fn asserts(sys: &System, irq: i32) -> bool {
    let hub = &sys.p.f4;
    let e = hub.exti.borrow();
    (0..20).any(|l| e.pr & e.imr & 1 << l != 0 && i32::from(hub.exti_irq[l]) == irq)
}

impl Peripheral for Exti {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let e = *sys.p.f4.exti.borrow();
        match offset {
            0x00 => e.imr,
            0x04 => e.emr,
            0x08 => e.rtsr,
            0x0C => e.ftsr,
            0x10 => self.swier & e.pr,
            0x14 => e.pr,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let hub = &sys.p.f4;
        let known = LINES | if offset == 0 { IMR_RESET } else { 0 };
        if offset > 0x14 || v & !known != 0 {
            sys.strict_unmodelled(self.base + offset, true);
        }
        let v = v & known;
        {
            let mut e = hub.exti.borrow_mut();
            match offset {
                0x00 => e.imr = v,
                0x04 => e.emr = v,
                0x08 => e.rtsr = v,
                0x0C => e.ftsr = v,
                0x10 => {
                    let new = v & !(self.swier & e.pr);
                    self.swier = v;
                    e.pr |= new & e.imr;
                    if new & e.emr != 0 {
                        hub.f0.event.set(true);
                    }
                }
                0x14 => {
                    e.pr &= !v;
                    self.swier &= !v;
                }
                _ => {}
            }
        }
        if matches!(offset, 0x00 | 0x10) {
            self.raise(sys);
        }
    }

    fn reset_model(&mut self, sys: &System) {
        self.swier = 0;
        *sys.p.f4.exti.borrow_mut() = crate::f4::ExtiState { imr: IMR_RESET, ..Default::default() };
    }
}

pub struct Syscfg {
    base: u32,
    cfgr2: u32,
}

impl Syscfg {
    pub fn new(base: u32) -> Self {
        Syscfg { base, cfgr2: 0 }
    }
}

impl Peripheral for Syscfg {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => sys.p.f4.f0.cfgr1.get(),
            0x08..=0x14 => sys.p.f4.exticr.borrow()[(offset as usize - 8) / 4],
            0x18 => self.cfgr2,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let hub = &sys.p.f4;
        let bad = || sys.strict_unmodelled(self.base + offset, true);
        match offset {
            0x00 => {
                // MEM_MODE, DMA remaps, fast-mode plus drive of PB6-PB9
                // (electrical only).
                if v & !0x000F_1F03 != 0 {
                    bad();
                }
                hub.f0.cfgr1.set(v & 0x000F_1F03);
                hub.f0.mem_mode.set(v as u8 & 3);
                sys.request_resched();
            }
            0x08..=0x14 => {
                // Ports A-D and F exist.
                if (0..4).any(|i| !matches!(v >> (4 * i) & 15, 0..=3 | 5)) {
                    bad();
                }
                hub.exticr.borrow_mut()[(offset as usize - 8) / 4] = v & 0xFFFF;
            }
            // Break sources that cannot happen here: a lockup stops the
            // run and SRAM parity never fails. The lock bits only set.
            0x18 => {
                if v & !0x103 != 0 {
                    bad();
                }
                self.cfgr2 |= v & 3;
            }
            _ => bad(),
        }
    }
    fn reset_model(&mut self, sys: &System) {
        self.cfgr2 = 0;
        sys.p.f4.f0.cfgr1.set(0);
        sys.p.f4.f0.mem_mode.set(0);
        *sys.p.f4.exticr.borrow_mut() = [0; 4];
    }
}

#[cfg(test)]
mod tests {
    use crate::f0::testkit::*;

    const E: u32 = 0x4001_0400;

    #[test]
    fn a_pin_edge_pends_the_shared_vector() {
        let m = clocked();
        assert_eq!(r(&m, E), 0x0F94_0000);
        w(&m, 0x4001_0008, 5 << 4); // EXTI1 from port F
        w(&m, E, 2);
        w(&m, E + 0xC, 2);
        let hub = &m.sys.p.f4;
        hub.drive_pin(&m.sys, 5, 1, Some(true));
        assert!(!pending(&m, 5), "rising edge not selected");
        hub.drive_pin(&m.sys, 5, 1, Some(false));
        assert!(pending(&m, 5));
        assert_eq!(r(&m, E + 0x14), 2);
        w(&m, E + 0x14, 2);
        assert_eq!(r(&m, E + 0x14), 0);
        assert_clean(&m);
    }

    #[test]
    fn software_triggers_and_reserved_lines() {
        let m = clocked();
        w(&m, E, 1 << 17);
        w(&m, E + 0x10, 1 << 17 | 1 << 3);
        assert_eq!(r(&m, E + 0x14), 1 << 17, "line 3 is masked");
        assert!(pending(&m, 2));
        w(&m, E + 0x14, 1 << 17);
        assert_eq!(r(&m, E + 0x10), 0);
        assert_clean(&m);
        w(&m, E + 8, 1 << 16);
        assert_eq!(errors(&m), [E + 8]);
    }
}
