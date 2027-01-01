//! System control space of an ARMv6-M core (Cortex-M0): SysTick, NVIC and
//! system control block as one window at 0xE000_E000 (DDI 0419 B3).
//!
//! Every register is word access only (B3.1.1); a narrower access is
//! UNPREDICTABLE, reported and dropped. Two priority bits. Registers of
//! ARMv7-M that ARMv6-M reserves (ICTR, ACTLR, CFSR, HFSR, MMFAR, BFAR,
//! CPACR, STIR) and those only a debugger can reach (SHCSR, DFSR, DHCSR)
//! are reported. VTOR reads 0 and ignores writes, as the Cortex-M0 has none.
//!
//! SysTick is event driven: it counts HCLK cycles, or HCLK/8 with
//! CLKSOURCE 0 (RM0360 §6.2), from an exact phase.

use super::nvic::irq;
use super::Peripheral;
use crate::system::System;

const BASE: u32 = 0xE000_E000;
const PRIO: u32 = 0xC0C0_C0C0;

pub struct ScsV6m {
    cpuid: u32,
    /// SysTick CALIB (chip property).
    calib: u32,
    scr: u32,
    enable: bool,
    tickint: bool,
    clksource: bool,
    countflag: bool,
    rvr: u32,
    /// Counter value at cycle `at`.
    cur: u32,
    at: u64,
}

impl ScsV6m {
    pub fn new(cpuid: u32, calib: u32) -> Self {
        ScsV6m {
            cpuid,
            calib,
            scr: 0,
            enable: false,
            tickint: false,
            clksource: false,
            countflag: false,
            rvr: 0,
            cur: 0,
            at: 0,
        }
    }

    fn cycles_per_tick(&self) -> u64 {
        if self.clksource { 1 } else { 8 }
    }

    /// Ticks from `at` to the first 1 to 0 transition (None: never).
    fn first_zero(&self) -> Option<u64> {
        match (self.cur, self.rvr) {
            (0, 0) => None,
            (0, r) => Some(u64::from(r) + 1),
            (c, _) => Some(u64::from(c)),
        }
    }

    /// Count up to `now`; pend the exception for a zero crossing.
    fn sync(&mut self, sys: &System, now: u64) {
        if !self.enable {
            self.at = now;
            return;
        }
        let per = self.cycles_per_tick();
        let n = now.saturating_sub(self.at) / per;
        if n == 0 {
            return;
        }
        self.at += n * per;
        let Some(z) = self.first_zero() else { return };
        if n < z {
            // Not at zero yet; from 0 the first tick reloads.
            self.cur = if self.cur == 0 { self.rvr - (n as u32 - 1) } else { self.cur - n as u32 };
            return;
        }
        self.countflag = true;
        if self.tickint {
            sys.p.nvic.borrow_mut().set_intr_pending(irq::SYSTICK);
        }
        let m = (n - z) % (u64::from(self.rvr) + 1);
        self.cur = if m == 0 { 0 } else { self.rvr - (m as u32 - 1) };
    }

    fn icsr(&self, sys: &System) -> u32 {
        let n = sys.p.nvic.borrow();
        let pend = |i: i32, bit: u32| u32::from(n.is_pending(i)) << bit;
        (sys.vect_active.get() & 0x3F)
            | n.get_pending_vector() << 12
            | u32::from(n.has_external_pending()) << 22
            | pend(irq::SYSTICK, 26)
            | pend(irq::PENDSV, 28)
            | pend(irq::NMI, 31)
    }
}

impl Peripheral for ScsV6m {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.sync(sys, sys.effective_instruction_count());
        match offset {
            0x010 => {
                let v = u32::from(self.enable)
                    | u32::from(self.tickint) << 1
                    | u32::from(self.clksource) << 2
                    | u32::from(self.countflag) << 16;
                self.countflag = false;
                v
            }
            0x014 => self.rvr,
            0x018 => self.cur,
            0x01C => self.calib,
            // ISER, ICER, ISPR, ICPR: one word each.
            0x100 | 0x180 => sys.p.nvic.borrow_mut().read(sys, 0x000),
            0x200 | 0x280 => sys.p.nvic.borrow_mut().read(sys, 0x100),
            0x400..=0x41C => sys.p.nvic.borrow_mut().read(sys, offset - 0x100),
            0xD00 => self.cpuid,
            0xD04 => self.icsr(sys),
            0xD08 => 0,
            0xD0C => 0xFA05_0000, // little endian
            0xD10 => self.scr,
            0xD14 => 1 << 9 | 1 << 3, // STKALIGN and UNALIGN_TRP: RAO
            0xD1C => (sys.p.nvic.borrow().exception_priority(irq::SVCALL) as u32) << 24,
            0xD20 => {
                let n = sys.p.nvic.borrow();
                (n.exception_priority(irq::PENDSV) as u32) << 16 | (n.exception_priority(irq::SYSTICK) as u32) << 24
            }
            _ => {
                sys.strict_unmodelled(BASE + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = sys.effective_instruction_count();
        self.sync(sys, now);
        let nvic = &sys.p.nvic;
        match offset {
            0x010 => {
                if !self.enable || self.clksource != (v & 4 != 0) {
                    self.at = now;
                }
                self.enable = v & 1 != 0;
                self.tickint = v & 2 != 0;
                self.clksource = v & 4 != 0;
                sys.request_resched();
            }
            0x014 => {
                self.rvr = v & 0x00FF_FFFF;
                sys.request_resched();
            }
            0x018 => {
                self.cur = 0;
                self.countflag = false;
                sys.request_resched();
            }
            0x01C => {}
            0x100 => {
                nvic.borrow_mut().write(sys, 0x000, v);
                // A line enabled while its level source is up pends.
                for i in 0..32 {
                    let up = sys.p.soc.irq_levels.borrow().iter().any(|&(l, _)| l == i);
                    if v & 1 << i != 0 && up && !nvic.borrow().is_pending(i as i32) && sys.vect_active.get() != 16 + i as u32 {
                        nvic.borrow_mut().set_intr_pending(i as i32);
                    }
                }
                sys.request_resched();
            }
            0x180 => nvic.borrow_mut().write(sys, 0x080, v),
            0x200 => {
                for i in (0..32).filter(|i| v & 1 << i != 0) {
                    nvic.borrow_mut().set_intr_pending(i);
                }
            }
            0x280 => nvic.borrow_mut().write(sys, 0x180, v),
            0x400..=0x41C => nvic.borrow_mut().write(sys, offset - 0x100, v & PRIO),
            0xD00 | 0xD08 | 0xD14 => {} // read-only; no VTOR
            0xD04 => {
                let mut n = nvic.borrow_mut();
                if v & 1 << 31 != 0 {
                    n.set_intr_pending(irq::NMI);
                }
                for (set, clr, i) in [(28, 27, irq::PENDSV), (26, 25, irq::SYSTICK)] {
                    if v & 1 << set != 0 {
                        n.set_intr_pending(i);
                    } else if v & 1 << clr != 0 {
                        n.clear_pending(i);
                    }
                }
            }
            0xD0C => {
                if v >> 16 == 0x05FA {
                    if v & 4 != 0 {
                        sys.p.soc.reset_request.set(Some("SYSRESETREQ"));
                        sys.request_resched();
                    }
                    if v & 2 != 0 {
                        // VECTCLRACTIVE: debug halt only.
                        sys.strict_unmodelled(BASE + offset, true);
                    }
                }
            }
            0xD10 => {
                self.scr = v & 0x16;
                sys.irq.pends_seen.set(sys.irq.pends.get());
            }
            0xD1C => nvic.borrow_mut().set_sys_handler_prio(11, (v >> 24) as u8 & 0xC0),
            0xD20 => {
                let mut n = nvic.borrow_mut();
                n.set_sys_handler_prio(14, (v >> 16) as u8 & 0xC0);
                n.set_sys_handler_prio(15, (v >> 24) as u8 & 0xC0);
            }
            _ => sys.strict_unmodelled(BASE + offset, true),
        }
    }

    fn read_sized(&mut self, sys: &System, offset: u32, size: u8) -> u32 {
        if size != 4 || offset & 3 != 0 {
            sys.strict_unmodelled(BASE + offset, false);
            return 0;
        }
        self.read(sys, offset)
    }
    fn write_sized(&mut self, sys: &System, offset: u32, size: u8, v: u32) {
        if size != 4 || offset & 3 != 0 {
            return sys.strict_unmodelled(BASE + offset, true);
        }
        self.write(sys, offset, v)
    }
    fn plain_word_write(&self) -> bool {
        false
    }

    fn next_event(&self, _sys: &System) -> Option<u64> {
        if !self.enable || !self.tickint {
            return None;
        }
        self.first_zero().map(|z| self.at + z * self.cycles_per_tick())
    }
    fn service(&mut self, sys: &System, now: u64) {
        self.sync(sys, now);
    }
    fn reset_model(&mut self, _sys: &System) {
        *self = ScsV6m::new(self.cpuid, self.calib);
    }
}
