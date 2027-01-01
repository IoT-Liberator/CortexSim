//! Independent watchdog, F4 PWR and DBGMCU.
//!
//! The IWDG counts LSI ticks (32 kHz nominal) and requests a chip reset at
//! zero; it keeps running in stop and standby. PWR keeps CR/CSR: backup
//! domain access, the voltage detector, the low-power mode selection the
//! core's SLEEPDEEP entry uses (`Mcu`), wake-up pins and flags. DBGMCU
//! returns the chip's IDCODE and keeps its freeze bits (stored only: there
//! is no debugger that halts the core for them).

use crate::peripherals::Peripheral;
use crate::system::System;

pub const LSI_HZ: u64 = 32_000;

pub struct Iwdg {
    base: u32,
    unlocked: bool,
    pr: u32,
    rlr: u32,
    running: bool,
    /// Virtual time (ps) at which the counter reaches 0: the LSI does not
    /// follow the core clock.
    expires: u128,
}

impl Iwdg {
    pub fn new(base: u32) -> Self {
        Iwdg { base, unlocked: false, pr: 0, rlr: 0xFFF, running: false, expires: 0 }
    }
    fn reload(&mut self, sys: &System, now: u64) {
        let div = 4u64 << self.pr.min(6);
        let ticks = div * (self.rlr as u64 + 1);
        self.expires = sys.p.soc.clocks.borrow().ps(now) + ticks as u128 * 1_000_000_000_000 / LSI_HZ as u128;
        sys.request_resched();
    }
}

impl Peripheral for Iwdg {
    /// Any reset stops the watchdog (RM0402 §20.3: once started it
    /// runs until the next reset).
    fn reset_model(&mut self, sys: &System) {
        *self = Iwdg::new(self.base);
        if sys.p.st.sig.hw_watchdog.get() {
            // Option byte WDG_SW = 0: it starts by itself.
            self.running = true;
            self.reload(sys, crate::soc::Soc::now(sys));
        }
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
        let now = crate::soc::Soc::now(sys);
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
    fn next_event(&self, sys: &System) -> Option<u64> {
        self.running.then(|| sys.p.soc.clocks.borrow().cycle_at_ps(self.expires))
    }
    fn service(&mut self, sys: &System, now: u64) {
        if self.running && sys.p.soc.clocks.borrow().ps(now) >= self.expires {
            sys.p.soc.reset_request.set(Some("IWDG"));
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
    fn schedules(&self) -> bool {
        false
    }
    fn reset_model(&mut self, sys: &System) {
        *self = Pwr::new(self.base);
        sys.p.st.backup_writable.set(false);
        let sig = &sys.p.st.sig;
        sig.pwr_cr.set(self.cr);
        sig.wkup_pins.set(0);
        sig.wkup_edge.set(false);
    }
    /// SBF is cleared by a power-on reset or CSBF only; WUF and the wake-up
    /// pin enables by any system reset, except the one that ends standby.
    fn system_reset(&mut self, sys: &System) {
        let sbf = self.csr & 2;
        let ewup = self.csr & 0x1C0;
        self.reset_model(sys);
        self.csr = sbf;
        let wake = sys.p.st.sig.standby_flags.take();
        if wake != 0 {
            self.csr |= wake | ewup;
            self.publish_pins(sys);
        }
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
            // VOSRDY and BRR follow at once.
            0x04 => {
                self.latch_wakeup(sys);
                self.csr | (1 << 14) | (self.csr >> 9 & 1) << 3 | u32::from(sys.p.f4.pvdo(&sys.p.st)) << 2
            }
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        match offset {
            0x00 => {
                self.latch_wakeup(sys);
                let pvdo = sys.p.f4.pvdo(&sys.p.st);
                self.cr = v & 0x0030_EFFF;
                sys.p.st.backup_writable.set(v & (1 << 8) != 0);
                // CWUF/CSBF are strobes clearing CSR flags.
                if v & 4 != 0 {
                    self.csr &= !1;
                }
                if v & 8 != 0 {
                    self.csr &= !2;
                }
                self.cr &= !0xC;
                sys.p.st.sig.pwr_cr.set(self.cr);
                sys.p.f4.pvd_changed(sys, pvdo);
            }
            0x04 => {
                self.latch_wakeup(sys);
                let rising = v & !self.csr;
                self.csr = (self.csr & !0x03C0) | (v & 0x03C0);
                // Enabling a pin that is already high is a wake-up event.
                let hub = &sys.p.st;
                for (bit, port, pin) in WKUP {
                    if rising & (1 << bit) != 0 && hub.level(port, pin) {
                        hub.sig.wkup_edge.set(true);
                    }
                }
                self.publish_pins(sys);
                self.latch_wakeup(sys);
            }
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }
}

/// Wake-up pins: enable bit in PWR_CSR, port, pin (RM0402 §5.4.2).
const WKUP: [(u32, u8, u8); 3] = [(8, 0, 0), (7, 2, 0), (6, 2, 1)];

impl Pwr {
    fn publish_pins(&self, sys: &System) {
        let m = WKUP.iter().enumerate().fold(0u8, |m, (i, w)| m | (((self.csr >> w.0) & 1) as u8) << i);
        sys.p.st.sig.wkup_pins.set(m);
    }
    /// A wake-up event since the last look sets WUF.
    fn latch_wakeup(&mut self, sys: &System) {
        let sig = &sys.p.st.sig;
        if sig.wkup_edge.get() || sig.rtc_edge.get() {
            self.csr |= 1;
            sig.wkup_edge.set(false);
            sig.rtc_edge.set(false);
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
    fn schedules(&self) -> bool {
        false
    }
    /// DBGMCU is reset by power-on only (RM0402 §30.16).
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
            0x04 => self.cr = v & 0xE7,
            0x08 => self.apb1_fz = v & 0x07E0_1DFF,
            0x0C => self.apb2_fz = v & 0x0007_0003,
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }
}
