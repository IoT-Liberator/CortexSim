//! Backup registers (UM ch. 4): 42 data halfwords in the backup domain,
//! writable with PMU_CTL.BKPWEN. The RTC calibration and outputs and the
//! tamper input are reported when used.

use crate::peripherals::Peripheral;
use crate::system::System;

pub struct Bkp {
    base: u32,
    data: [u16; 42],
    octl: u32,
    tpctl: u32,
    epoch: u32,
}

/// Index of the data register at `offset`: DATA0-9 at 0x04, DATA10-41 at
/// 0x40.
fn slot(offset: u32) -> Option<usize> {
    match offset {
        0x04..=0x28 => Some((offset as usize - 0x04) / 4),
        0x40..=0xBC => Some(10 + (offset as usize - 0x40) / 4),
        _ => None,
    }
}

impl Bkp {
    pub fn new(base: u32) -> Self {
        Bkp { base, data: [0; 42], octl: 0, tpctl: 0, epoch: 0 }
    }

    fn sync(&mut self, sys: &System) {
        let e = sys.p.f4.backup_resets.get();
        if e != self.epoch {
            *self = Bkp { epoch: e, ..Bkp::new(self.base) };
        }
    }
}

impl Peripheral for Bkp {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.sync(sys);
        match (offset, slot(offset)) {
            (_, Some(i)) => self.data[i] as u32,
            (0x2C, _) => self.octl,
            (0x30, _) => self.tpctl,
            // TPCS: no tamper event ever happens.
            (0x34, _) => 0,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        self.sync(sys);
        if !sys.p.f4.backup_writable.get() {
            return;
        }
        match (offset, slot(offset)) {
            (_, Some(i)) => self.data[i] = v as u16,
            (0x2C, _) => {
                if v != 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                }
                self.octl = v & 0xC3FF;
            }
            (0x30, _) => {
                if v & 1 != 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                }
                self.tpctl = v & 3;
            }
            // Flag clears; the tamper interrupt enable is reported.
            (0x34, _) if v & !3 == 0 => {}
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }

    /// Kept through every reset but the backup domain's.
    fn reset_model(&mut self, _sys: &System) {}
}
