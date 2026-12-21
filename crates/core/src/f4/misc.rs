//! Independent watchdog, F4 PWR and DBGMCU.
//!
//! The IWDG counts LSI ticks (32 kHz nominal) and requests a chip reset at
//! zero. PWR keeps CR/CSR (VOS, backup-domain access); low-power modes are
//! reported. DBGMCU returns the chip's IDCODE and keeps its freeze bits.

use super::F4Hub;
use crate::peripherals::Peripheral;
use crate::system::System;

pub const LSI_HZ: u64 = 32_000;

pub struct Iwdg {
    base: u32,
    unlocked: bool,
    pr: u32,
    rlr: u32,
    running: bool,
    /// Cycle at which the counter reaches 0.
    expires: u64,
}

impl Iwdg {
    pub fn new(base: u32) -> Self {
        Iwdg { base, unlocked: false, pr: 0, rlr: 0xFFF, running: false, expires: 0 }
    }
    fn reload(&mut self, sys: &System, now: u64) {
        let div = 4u64 << self.pr.min(6);
        let ticks = div * (self.rlr as u64 + 1);
        let hclk = sys.p.f4.clocks.borrow().current().hclk as u64;
        self.expires = now + ticks * hclk / LSI_HZ;
        sys.request_resched();
    }
}

impl Peripheral for Iwdg {
    /// Any reset stops the watchdog (RM0402 §19.3.2: once started it
    /// runs until the next reset).
    fn reset_model(&mut self, sys: &System) {
        *self = Iwdg::new(self.base);
        sys.request_resched();
    }
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            0x04 => self.pr,
            0x08 => self.rlr,
            0x0C => 0, // PVU/RVU: updates complete at once
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = F4Hub::now(sys);
        match offset {
            0x00 => match v & 0xFFFF {
                0x5555 => self.unlocked = true,
                0xAAAA => {
                    self.unlocked = false;
                    if self.running {
                        self.reload(sys, now);
                    }
                }
                0xCCCC => {
                    self.unlocked = false;
                    self.running = true;
                    self.reload(sys, now);
                }
                _ => self.unlocked = false,
            },
            0x04 if self.unlocked => self.pr = v & 7,
            0x08 if self.unlocked => self.rlr = v & 0xFFF,
            0x04 | 0x08 => {}
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }
    fn next_event(&self, _sys: &System) -> Option<u64> {
        if self.running { Some(self.expires) } else { None }
    }
    fn service(&mut self, sys: &System, now: u64) {
        if self.running && now >= self.expires {
            sys.p.f4.reset_request.set(Some("IWDG"));
            self.running = false;
        }
    }
}

pub struct Pwr {
    base: u32,
    cr: u32,
    csr: u32,
}

impl Pwr {
    pub fn new(base: u32) -> Self {
        Pwr { base, cr: 0x0000_8000, csr: 0 }
    }
}

impl Peripheral for Pwr {
    fn reset_model(&mut self, sys: &System) {
        *self = Pwr::new(self.base);
        sys.p.f4.backup_writable.set(false);
    }
    fn peek(&self, offset: u32) -> Option<u32> {
        match offset {
            0x00 => Some(self.cr),
            _ => None,
        }
    }
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => self.cr,
            // VOSRDY follows at once.
            0x04 => self.csr | (1 << 14),
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        match offset {
            0x00 => {
                self.cr = v & 0x000F_FFFF;
                sys.p.f4.backup_writable.set(v & (1 << 8) != 0);
                // CWUF/CSBF are strobes clearing CSR flags.
                if v & 4 != 0 {
                    self.csr &= !1;
                }
                if v & 8 != 0 {
                    self.csr &= !2;
                }
                self.cr &= !0xC;
                if v & 0x0000_0013 != 0 {
                    // Low-power deep-sleep, power-down, PVD.
                    sys.strict_unmodelled(self.base + offset, true);
                }
            }
            0x04 => {
                self.csr = (self.csr & !0x0300) | (v & 0x0300);
                if v & 0x0300 != 0 {
                    // Wake-up pins, backup regulator.
                    sys.strict_unmodelled(self.base + offset, true);
                }
            }
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }
}

pub struct Dbgmcu {
    base: u32,
    idcode: u32,
    cr: u32,
    apb1_fz: u32,
    apb2_fz: u32,
}

impl Dbgmcu {
    pub fn new(base: u32, idcode: u32) -> Self {
        Dbgmcu { base, idcode, cr: 0, apb1_fz: 0, apb2_fz: 0 }
    }
}

impl Peripheral for Dbgmcu {
    /// DBGMCU is reset by power-on only (RM0402 §38.16).
    fn system_reset(&mut self, _sys: &System) {}
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => self.idcode,
            0x04 => self.cr,
            0x08 => self.apb1_fz,
            0x0C => self.apb2_fz,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        match offset {
            0x00 => {}
            // Debug-in-low-power and freeze bits have no effect without a
            // debugger halting the core.
            0x04 => self.cr = v,
            0x08 => self.apb1_fz = v,
            0x0C => self.apb2_fz = v,
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }
}
