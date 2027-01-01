//! STM32F0 flash controller (RM0360 §3): unlock sequences, halfword
//! programming with the erased check, page and mass erase, option bytes
//! with their loader, write protection, and the busy time.
//!
//! While an operation runs the flash stalls every access to it, the
//! instruction fetch included (`F0Hub::flash_busy_until`); code in SRAM
//! keeps going. A wrong key and a program access that is not a halfword
//! end in a bus error. Times are the typical values of the datasheet
//! (DS9773 flash characteristics, INFERRED). Not modelled: read protection
//! effects (level 1 only matters to a debugger or a RAM boot).

use super::PS;
use crate::peripherals::Peripheral;
use crate::system::System;
use std::cell::Cell;

pub const OPTIONS_BASE: u32 = 0x1FFF_F800;
/// System memory of the F030x8 (RM0360 §2.2.2).
pub const SYSMEM_BASE: u32 = 0x1FFF_EC00;
/// RDP 0xAA (level 0), everything else erased, each with its complement.
pub const OPTIONS_FACTORY: [u8; 12] = [0xAA, 0x55, 0xFF, 0, 0xFF, 0, 0xFF, 0, 0xFF, 0, 0xFF, 0];

const KEY1: u32 = 0x4567_0123;
const KEY2: u32 = 0xCDEF_89AB;
const PAGE: u32 = 1024;
const PROGRAM_PS: u128 = 53_500_000; // 53.5 us
const ERASE_PS: u128 = 30_000_000_000; // 30 ms

const PGERR: u32 = 1 << 2;
const WRPRTERR: u32 = 1 << 4;
const EOP: u32 = 1 << 5;

const PG: u32 = 1;
const PER: u32 = 1 << 1;
const MER: u32 = 1 << 2;
const OPTPG: u32 = 1 << 4;
const OPTER: u32 = 1 << 5;
const STRT: u32 = 1 << 6;
const LOCK: u32 = 1 << 7;
const OPTWRE: u32 = 1 << 9;

#[derive(Clone, Copy, PartialEq)]
enum Lock {
    Locked,
    Key1,
    Open,
    /// Wrong key: closed until a reset.
    Dead,
}

pub struct Flash {
    base: u32,
    irq: u16,
    start: u32,
    size: u32,
    acr: u32,
    sr: u32,
    cr: u32,
    ar: u32,
    lock: Lock,
    optlock: Lock,
    /// Cycle the running operation ends.
    ends: Option<u64>,
    /// Option bytes as the loader took them at the last reset.
    obr: u32,
    wrpr: u32,
}

impl Flash {
    pub fn new(base: u32, irq: u16, start: u32, size: u32) -> Self {
        let mut f = Flash {
            base, irq, start, size,
            acr: 0, sr: 0, cr: 0, ar: 0,
            lock: Lock::Locked, optlock: Lock::Locked,
            ends: None, obr: 0, wrpr: 0,
        };
        f.load_options(&OPTIONS_FACTORY);
        f
    }

    /// The option byte loader: a pair that does not match its complement
    /// counts as erased and sets OPTERR.
    fn load_options(&mut self, o: &[u8; 12]) {
        let mut err = false;
        let mut get = |i: usize| {
            let ok = o[2 * i] == !o[2 * i + 1];
            err |= !ok;
            if ok { o[2 * i] as u32 } else { 0xFF }
        };
        let (rdp, user, d0, d1) = (get(0), get(1), get(2), get(3));
        self.wrpr = get(4) | get(5) << 8 | 0xFFFF_0000;
        let level = match rdp { 0xAA => 0, 0xCC => 3, _ => 1 };
        self.obr = u32::from(err) | level << 1 | user << 8 | d0 << 16 | d1 << 24;
    }

    fn finish(&mut self, sys: &System, now: u64) {
        if self.ends.is_some_and(|e| now >= e) {
            self.ends = None;
            self.sr |= EOP;
            self.cr &= !STRT;
        }
        self.update_irq(sys);
    }

    fn update_irq(&self, sys: &System) {
        let l = self.sr & EOP != 0 && self.cr & 1 << 12 != 0
            || self.sr & (PGERR | WRPRTERR) != 0 && self.cr & 1 << 10 != 0;
        sys.p.soc.irq_level(sys, self.irq, self.base, l);
    }

    fn begin(&mut self, sys: &System, now: u64, ps: u128) -> u64 {
        let hclk = super::clocks(sys).hclk as u128;
        let end = now + (ps * hclk).div_ceil(PS) as u64;
        self.ends = Some(end);
        sys.p.soc.core.flash_busy_until.set(end);
        sys.request_resched();
        end
    }

    fn protected(&self, addr: u32) -> bool {
        self.wrpr >> ((addr - self.start) / 4096) & 1 == 0
    }

    fn start_erase(&mut self, sys: &System, now: u64) {
        let hub = &sys.p.st;
        match self.cr & (PER | MER | OPTER | PG | OPTPG) {
            PER => {
                let page = self.ar & !(PAGE - 1);
                if page.wrapping_sub(self.start) >= self.size {
                    return sys.strict_unmodelled(self.base + 0x14, true);
                }
                if self.protected(page) {
                    self.sr |= WRPRTERR;
                    self.cr &= !STRT;
                } else {
                    let end = self.begin(sys, now, ERASE_PS);
                    hub.flash_erase_req.borrow_mut().push((page, PAGE, now, end));
                }
            }
            MER => {
                if (0..self.size / 4096).any(|i| self.wrpr >> i & 1 == 0) {
                    self.sr |= WRPRTERR;
                    self.cr &= !STRT;
                } else {
                    let end = self.begin(sys, now, ERASE_PS);
                    hub.flash_erase_req.borrow_mut().push((self.start, self.size, now, end));
                }
            }
            OPTER if self.cr & OPTWRE != 0 => {
                self.begin(sys, now, ERASE_PS);
                sys.p.soc.core.options.set(Some([0xFF; 12]));
            }
            // No or several operations selected.
            _ => sys.strict_unmodelled(self.base + 0x10, true),
        }
    }

    /// One of the two key registers.
    fn key(sys: &System, l: &mut Lock, v: u32) {
        *l = match (*l, v) {
            (Lock::Locked, KEY1) => Lock::Key1,
            (Lock::Key1, KEY2) => Lock::Open,
            _ => {
                sys.p.soc.core.bus_error.set(true);
                Lock::Dead
            }
        };
    }
}

impl Peripheral for Flash {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let now = crate::soc::Soc::now(sys);
        self.finish(sys, now);
        match offset {
            // PRFTBS follows PRFTBE.
            0x00 => self.acr | (self.acr & 0x10) << 1,
            0x04 | 0x08 => 0,
            0x0C => self.sr | u32::from(self.ends.is_some()),
            0x10 => {
                self.cr
                    | if self.lock != Lock::Open { LOCK } else { 0 }
                    | if self.optlock == Lock::Open { OPTWRE } else { 0 }
            }
            0x1C => self.obr,
            0x20 => self.wrpr,
            _ => {
                sys.strict_unmodelled(self.base + offset, false); // AR is write-only
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = crate::soc::Soc::now(sys);
        self.finish(sys, now);
        match offset {
            0x00 => {
                self.acr = v & 0x17;
                if v & 7 > 1 {
                    sys.strict_unmodelled(self.base, true); // reserved latency
                }
                sys.p.f0.latency.set(v & 7);
            }
            0x04 => Self::key(sys, &mut self.lock, v),
            0x08 => {
                Self::key(sys, &mut self.optlock, v);
                if self.optlock == Lock::Open {
                    self.cr |= OPTWRE;
                }
            }
            0x0C => self.sr &= !(v & (PGERR | WRPRTERR | EOP)),
            0x10 | 0x14 if self.ends.is_some() || self.lock != Lock::Open => {
                // Writes during an operation or while locked have no effect.
                sys.strict_unmodelled(self.base + offset, true);
            }
            0x10 => {
                if v & LOCK != 0 {
                    self.lock = Lock::Locked;
                    self.cr &= !(PG | PER | MER | OPTPG | OPTER);
                    return;
                }
                if v & OPTWRE == 0 {
                    self.optlock = Lock::Locked;
                }
                let optwre = if self.optlock == Lock::Open { OPTWRE } else { 0 };
                self.cr = v & 0x1477 & !OPTWRE | optwre;
                if v & 1 << 13 != 0 {
                    // OBL_LAUNCH: reload the option bytes through a reset.
                    sys.p.soc.reset_request.set(Some("OBL_LAUNCH"));
                    sys.request_resched();
                } else if v & STRT != 0 {
                    self.start_erase(sys, now);
                }
            }
            0x14 => self.ar = v,
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
        self.update_irq(sys);
    }

    /// A store into the main flash, or into the option bytes when `cells`
    /// is empty.
    fn flash_store(&mut self, sys: &System, addr: u32, size: u32, v: u32, cells: &[Cell<u8>]) {
        let now = crate::soc::Soc::now(sys);
        self.finish(sys, now);
        if size != 2 {
            sys.p.soc.core.bus_error.set(true);
            return;
        }
        if cells.is_empty() {
            let mut o = sys.p.soc.core.options.get().unwrap_or(OPTIONS_FACTORY);
            let i = (addr - OPTIONS_BASE) as usize;
            if self.lock != Lock::Open || self.cr & OPTPG == 0 || self.optlock != Lock::Open {
                return sys.strict_unmodelled(addr, true);
            }
            if o[i] != 0xFF || o[i + 1] != 0xFF {
                self.sr |= PGERR;
            } else {
                // The hardware computes the complement.
                o[i] = v as u8;
                o[i + 1] = !v as u8;
                sys.p.soc.core.options.set(Some(o));
                self.begin(sys, now, PROGRAM_PS);
            }
        } else if self.lock != Lock::Open || self.cr & PG == 0 {
            sys.strict_unmodelled(addr, true);
        } else if self.protected(addr) {
            self.sr |= WRPRTERR;
        } else if v != 0 && (cells[0].get(), cells[1].get()) != (0xFF, 0xFF) {
            self.sr |= PGERR;
        } else {
            cells[0].set(v as u8);
            cells[1].set((v >> 8) as u8);
            sys.p.st.flash_programmed.set(sys.p.st.flash_programmed.get() + 1);
            self.begin(sys, now, PROGRAM_PS);
        }
        self.update_irq(sys);
    }

    fn next_event(&self, _sys: &System) -> Option<u64> {
        self.ends
    }
    fn service(&mut self, sys: &System, now: u64) {
        self.finish(sys, now);
    }

    fn reset_model(&mut self, sys: &System) {
        *self = Flash::new(self.base, self.irq, self.start, self.size);
        if let Some(o) = sys.p.soc.core.options.get() {
            self.load_options(&o);
        }
        sys.p.soc.core.flash_busy_until.set(0);
        sys.p.f0.latency.set(0);
        self.update_irq(sys);
    }
}

#[cfg(test)]
mod tests {
    use crate::f0::testkit::*;
    use crate::mcu::Mcu;

    const F: u32 = 0x4002_2000;

    fn store(m: &mut Mcu, a: u32, v: u16) {
        use crate::cpu::Memory;
        m.mem.write16(a, v);
    }
    fn half(m: &Mcu, a: u32) -> u16 {
        use crate::cpu::Memory;
        m.mem.read16(a)
    }
    fn unlock(m: &Mcu) {
        w(m, F + 4, 0x4567_0123);
        w(m, F + 4, 0xCDEF_89AB);
    }

    #[test]
    fn program_erase_and_their_times() {
        let mut m = chip();
        assert_eq!(r(&m, F + 0x10), 0x80);
        unlock(&m);
        assert_eq!(r(&m, F + 0x10), 0);
        w(&m, F + 0x10, 1);
        store(&mut m, 0x0800_FC00, 0x1234);
        assert_eq!(r(&m, F + 0xC), 1, "BSY");
        run(&mut m, 428); // 53.5 us at 8 MHz
        assert_eq!(r(&m, F + 0xC), 1 << 5, "EOP");
        w(&m, F + 0xC, 1 << 5);
        assert_eq!(half(&m, 0x0800_FC00), 0x1234);
        // Not erased: PGERR and unchanged; zero is always allowed.
        store(&mut m, 0x0800_FC00, 0x1230);
        assert_eq!(r(&m, F + 0xC), 1 << 2);
        assert_eq!(half(&m, 0x0800_FC00), 0x1234);
        w(&m, F + 0xC, 1 << 2);
        store(&mut m, 0x0800_FC00, 0);
        assert_eq!(half(&m, 0x0800_FC00), 0);
        run(&mut m, 430);
        w(&m, F + 0x10, 2);
        w(&m, F + 0x14, 0x0800_FC10);
        w(&m, F + 0x10, 0x42);
        run(&mut m, 239_000);
        assert_eq!(r(&m, F + 0xC) & 1, 1);
        run(&mut m, 1_100);
        assert_eq!(r(&m, F + 0xC) & 1, 0);
        assert_eq!(half(&m, 0x0800_FC00), 0xFFFF);
        assert_eq!(half(&m, 0x0800_00C0), 0xE7FE, "other pages kept");
        assert_clean(&m);
    }

    #[test]
    fn locked_flash_wrong_keys_and_widths() {
        let mut m = chip();
        store(&mut m, 0x0800_FC00, 0x1234);
        assert_eq!(half(&m, 0x0800_FC00), 0xFFFF);
        w(&m, F + 0x10, 1);
        assert_eq!(errors(&m), [0x0800_FC00, F + 0x10]);
        w(&m, F + 4, 1);
        assert!(m.sys.p.soc.core.bus_error.take());
        unlock(&m);
        assert!(m.sys.p.soc.core.bus_error.take());
        assert_eq!(r(&m, F + 0x10) & 0x80, 0x80, "closed until reset");
        m.system_reset(0, Some(0x0800_0000));
        unlock(&m);
        w(&m, F + 0x10, 1);
        assert!(!m.sys.p.soc.core.bus_error.get());
        use crate::cpu::Memory;
        m.mem.write32(0x0800_FC00, 5);
        assert!(m.sys.p.soc.core.bus_error.take());
        assert_eq!(half(&m, 0x0800_FC00), 0xFFFF);
    }

    #[test]
    fn option_bytes_take_effect_after_the_loader_ran() {
        let mut m = chip();
        assert_eq!(r(&m, F + 0x1C), 0xFFFF_FF00);
        unlock(&m);
        w(&m, F + 8, 0x4567_0123);
        w(&m, F + 8, 0xCDEF_89AB);
        w(&m, F + 0x10, 1 << 9 | 1 << 5);
        w(&m, F + 0x10, 1 << 9 | 1 << 5 | 1 << 6);
        run(&mut m, 240_100);
        w(&m, F + 0x10, 1 << 9 | 1 << 4);
        for (a, v) in [(0u32, 0xAAu32), (4, 0x5A), (8, 0xFE)] {
            m.sys.p.chip_flash_store(&m.sys, 0x1FFF_F800 + a, 2, v, &[]);
            run(&mut m, 430);
        }
        assert_eq!(m.sys.p.soc.core.option_read(0x1FFF_F804, 2), Some(0xA55A));
        assert_eq!(r(&m, F + 0x20), 0xFFFF_FFFF);
        w(&m, F + 0x10, 1 << 13 | 1 << 9);
        assert_eq!(m.sys.p.soc.reset_request.take(), Some("OBL_LAUNCH"));
        m.system_reset(crate::f0::rcc::CSR_OBLRSTF, Some(0x0800_0000));
        assert_eq!(r(&m, F + 0x20), 0xFFFF_FFFE, "first sector protected");
        assert_eq!(r(&m, F + 0x1C) >> 16 & 0xFF, 0x5A);
        // The erased pairs (0xFFFF) do not match their complement.
        assert_eq!(r(&m, F + 0x1C) & 1, 1);
        unlock(&m);
        w(&m, F + 0x10, 1);
        store(&mut m, 0x0800_0400, 1);
        assert_eq!(r(&m, F + 0xC), 1 << 4, "WRPRTERR");
        assert_clean(&m);
    }

    #[test]
    fn registers_are_word_only() {
        let m = chip();
        m.sys.p.write(&m.sys, F, 1, 0x10);
        assert_eq!(r(&m, F), 0);
        assert_eq!(errors(&m), [F]);
    }
}
