//! Power management unit (UM ch. 3): backup-domain write enable, LDO output
//! voltage, high-driver mode. The supply is a constant 3.3 V, so the low
//! voltage detector never trips. The settings of Deep-sleep and Standby
//! modes and the wake-up pin are reported: those modes are not modelled.

use crate::peripherals::Peripheral;
use crate::system::System;

const HDEN: u32 = 1 << 16;
const HDS: u32 = 1 << 17;

pub struct Pmu {
    base: u32,
    ctl: u32,
}

impl Pmu {
    pub fn new(base: u32) -> Self {
        Pmu { base, ctl: 0xC000 }
    }
}

impl Peripheral for Pmu {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => self.ctl,
            // LDOVSRF; HDRF and HDSRF follow HDEN and HDS at once (the
            // manual gives no time).
            0x04 => 1 << 14 | self.ctl & (HDEN | HDS),
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        match offset {
            0x00 => {
                // Low-power mode settings, reserved bits, the reserved
                // voltage code 00.
                if v & 0xFFFC_3E03 != 0 || v & 0xC000 == 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                }
                let mut c = v & 0x000F_DDF3; // WURST and STBRST read 0
                if c & HDEN == 0 {
                    c &= !HDS;
                }
                self.ctl = c;
                sys.p.f4.backup_writable.set(v & (1 << 8) != 0);
            }
            0x04 => {
                if v & (1 << 8) != 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                }
            }
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }

    fn reset_model(&mut self, sys: &System) {
        *self = Pmu::new(self.base);
        sys.p.f4.backup_writable.set(false);
    }
}
