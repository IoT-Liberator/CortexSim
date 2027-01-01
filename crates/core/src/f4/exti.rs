//! The STM32F4 SYSCFG registers that route GPIO ports to EXTI lines
//! (EXTICR1-4), plus MEMRMP/PMC/CMPCR.

use crate::peripherals::Peripheral;
use crate::system::System;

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
            0x08..=0x14 => sys.p.st.exticr.borrow()[((offset - 8) / 4) as usize],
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
            0x08..=0x14 => sys.p.st.exticr.borrow_mut()[((offset - 8) / 4) as usize] = v & 0xFFFF,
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
        *sys.p.st.exticr.borrow_mut() = [0; 4];
        self.memrmp = 0;
        self.pmc = 0;
        self.cmpcr = 0;
        self.cfgr = 0;
        self.cfgr2 = 0;
    }
}
