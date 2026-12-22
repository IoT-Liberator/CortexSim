//! STM32F4 EXTI (RM0402 §10.3) and the SYSCFG registers that route GPIO
//! ports to EXTI lines (EXTICR1-4) plus MEMRMP/PMC/CMPCR. The state lives
//! in the hub; GPIO level changes raise lines through `F4Hub::pin_changed`.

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
        let e = sys.p.f4.exti.borrow();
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
        let hub = &sys.p.f4;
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
        *sys.p.f4.exti.borrow_mut() = Default::default();
    }
}

pub struct Syscfg {
    base: u32,
    memrmp: u32,
    pmc: u32,
    cmpcr: u32,
    cfgr: u32,
    cfgr2: u32,
}

impl Syscfg {
    pub fn new(base: u32) -> Self {
        Syscfg { base, memrmp: 0, pmc: 0, cmpcr: 0, cfgr: 0, cfgr2: 0 }
    }
}

impl Peripheral for Syscfg {
    fn schedules(&self) -> bool {
        false
    }
    fn peek(&self, offset: u32) -> Option<u32> {
        match offset {
            0x00 => Some(self.memrmp),
            0x04 => Some(self.pmc),
            0x20 => Some(self.cmpcr),
            0x2C => Some(self.cfgr),
            _ => None,
        }
    }
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => self.memrmp,
            0x04 => self.pmc,
            0x08..=0x14 => sys.p.f4.exticr.borrow()[((offset - 8) / 4) as usize],
            // READY follows CMP_PD at once.
            0x20 => self.cmpcr | ((self.cmpcr & 1) << 8),
            0x2C => self.cfgr,
            0x1C => self.cfgr2,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        match offset {
            0x00 => {
                self.memrmp = v & 3;
                if self.memrmp != 0 {
                    // Remapping address 0 is not modelled.
                    sys.strict_unmodelled(self.base + offset, true);
                }
            }
            0x04 => self.pmc = v & (1 << 16), // ADC1DC2
            0x08..=0x14 => sys.p.f4.exticr.borrow_mut()[((offset - 8) / 4) as usize] = v & 0xFFFF,
            0x20 => self.cmpcr = v & 1,
            // I2CFMP1 fast-mode-plus drive.
            0x2C => self.cfgr = v & 3,
            0x1C => {
                self.cfgr2 |= v & 5; // set-only
                if v & 5 != 0 {
                    // Lockup and PVD as timer break sources.
                    sys.strict_unmodelled(self.base + offset, true);
                }
            }
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }
    fn reset_model(&mut self, sys: &System) {
        *sys.p.f4.exticr.borrow_mut() = [0; 4];
        self.memrmp = 0;
        self.pmc = 0;
        self.cmpcr = 0;
        self.cfgr = 0;
        self.cfgr2 = 0;
    }
}
