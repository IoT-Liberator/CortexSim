//! Flash memory controller of the high-density parts (UM ch. 2): one bank
//! of 2 KiB pages, key unlock, halfword and word programming, page and mass
//! erase, option bytes with write and security protection.
//!
//! Busy times are the datasheet's typical values (table 4-21): 37.5 us per
//! programming operation (given for a word; no separate halfword figure),
//! 45 ms per page, 1 s for a 256 KiB mass erase (a larger flash in
//! proportion, INFERRED). The maxima (86 us, 200 ms,
//! 4.8 s) are not modelled. The first 256 KiB run without wait states, so
//! WS has no effect on timing. The CPU keeps running while BUSY is set: the
//! manual states no stall rule, only that the bank should not be read.

use super::{cycle_at, now_ps, US};
use crate::chip::ChipDesc;
use crate::peripherals::Peripheral;
use crate::system::System;
use std::cell::Cell;

pub const KEY0: u32 = 0x4567_0123;
pub const KEY1: u32 = 0xCDEF_89AB;
pub const PAGE: u32 = 0x800;
pub const OB_BASE: u32 = 0x1FFF_F800;
const OB_LEN: u32 = 16;

pub const PROGRAM_PS: u128 = 75 * US / 2;
pub const PAGE_ERASE_PS: u128 = 45_000 * US;
/// Per 256 KiB.
pub const MASS_ERASE_PS: u128 = 1_000_000 * US;

const BUSY: u32 = 1;
const PGERR: u32 = 1 << 2;
const WPERR: u32 = 1 << 4;
const ENDF: u32 = 1 << 5;

const PG: u32 = 1;
const PER: u32 = 1 << 1;
const MER: u32 = 1 << 2;
const OBPG: u32 = 1 << 4;
const OBER: u32 = 1 << 5;
const START: u32 = 1 << 6;
const LK: u32 = 1 << 7;
const OBWEN: u32 = 1 << 9;
const ERRIE: u32 = 1 << 10;
const ENDIE: u32 = 1 << 12;

/// Unlock state: keys seen, or refused until the next reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Key {
    Locked,
    First,
    Open,
    Refused,
}

pub struct Fmc {
    base: u32,
    irq: u16,
    flash_base: u32,
    flash_size: u32,
    key: Key,
    obkey: Key,
    ws: u32,
    wsen: u32,
    stat: u32,
    ctl: u32,
    addr: u32,
    busy_until: Option<u128>,
    /// Option bytes as they stand in the array, and as loaded at reset.
    ob: [u8; OB_LEN as usize],
    loaded: [u8; OB_LEN as usize],
}

impl Fmc {
    pub fn new(base: u32, irq: u16, chip: &ChipDesc) -> Self {
        let mut ob = [0xFFu8; OB_LEN as usize];
        for w in chip.id_words.iter().filter(|w| (OB_BASE..OB_BASE + OB_LEN).contains(&w.addr)) {
            let o = (w.addr - OB_BASE) as usize;
            ob[o..o + 4].copy_from_slice(&w.value.to_le_bytes());
        }
        Fmc {
            base,
            irq,
            flash_base: chip.flash_base,
            flash_size: chip.flash_size,
            key: Key::Locked,
            obkey: Key::Locked,
            ws: 0,
            wsen: 0,
            stat: 0,
            ctl: 0,
            addr: 0,
            busy_until: None,
            ob,
            loaded: ob,
        }
    }

    /// Security protection: on unless SPC holds 0xA5 with its complement.
    fn spc(&self) -> bool {
        self.loaded[..2] != [0xA5, 0x5A]
    }

    /// Option byte `i` (0 SPC, 1 USER, 2-3 DATA, 4-7 WP); a byte whose
    /// complement does not match reads as erased.
    fn option(&self, i: usize) -> u32 {
        let (v, n) = (self.loaded[2 * i], self.loaded[2 * i + 1]);
        if v == !n { v as u32 } else { 0xFF }
    }

    fn wp(&self) -> u32 {
        (0..4).fold(0, |a, i| a | self.option(4 + i) << (8 * i))
    }

    /// Flash address `a` is protected from erase and programming: a clear
    /// WP bit covers two pages, bit 31 the rest; security protection covers
    /// the first 4 KiB.
    fn protected(&self, a: u32) -> bool {
        let unit = ((a - self.flash_base) / 0x1000).min(31);
        self.wp() >> unit & 1 == 0 || (self.spc() && a - self.flash_base < 0x1000)
    }

    fn update_irq(&self, sys: &System) {
        let level = (self.stat & ENDF != 0 && self.ctl & ENDIE != 0)
            || (self.stat & (PGERR | WPERR) != 0 && self.ctl & ERRIE != 0);
        sys.p.f4.irq_level(sys, self.irq, self.base, level);
    }

    fn sync(&mut self, sys: &System) {
        if self.busy_until.is_some_and(|t| now_ps(sys) >= t) {
            self.busy_until = None;
            self.stat |= ENDF;
            self.ctl &= !START;
            self.update_irq(sys);
        }
    }

    fn busy(&mut self, sys: &System, ps: u128) {
        self.busy_until = Some(now_ps(sys) + ps);
        sys.request_resched();
    }

    /// Erase `len` bytes at `addr` in `ps`.
    fn erase(&mut self, sys: &System, addr: u32, len: u32, ps: u128) {
        self.busy(sys, ps);
        let start = crate::f4::F4Hub::now(sys);
        let end = cycle_at(sys, now_ps(sys) + ps);
        sys.p.f4.flash_erase_req.borrow_mut().push((addr, len, start, end));
    }

    fn mass_erase(&mut self, sys: &System) {
        let ps = MASS_ERASE_PS * u128::from(self.flash_size / 0x4_0000);
        self.erase(sys, self.flash_base, self.flash_size, ps);
    }

    fn start(&mut self, sys: &System) {
        match self.ctl & (PG | PER | MER | OBPG | OBER) {
            PER => {
                let a = self.addr;
                if a.wrapping_sub(self.flash_base) >= self.flash_size {
                    // Page address outside the flash: not described.
                    sys.strict_unmodelled(self.base + 0x14, true);
                    self.ctl &= !START;
                } else if self.protected(a & !(PAGE - 1)) {
                    self.stat |= WPERR;
                    self.ctl &= !START;
                } else {
                    self.erase(sys, a & !(PAGE - 1), PAGE, PAGE_ERASE_PS);
                }
            }
            MER => {
                if (0..self.flash_size / PAGE).any(|p| self.protected(self.flash_base + p * PAGE)) {
                    self.stat |= WPERR;
                    self.ctl &= !START;
                } else {
                    self.mass_erase(sys);
                }
            }
            OBER if self.ctl & OBWEN != 0 => {
                self.ob = [0xFF; OB_LEN as usize];
                self.erase(sys, OB_BASE, OB_LEN, PAGE_ERASE_PS);
            }
            _ => {
                // No or several operations selected.
                sys.strict_unmodelled(self.base + 0x10, true);
                self.ctl &= !START;
            }
        }
    }

    /// One step of a key sequence; a wrong key locks until the next reset
    /// and raises a bus error.
    fn key_step(&self, sys: &System, k: Key, offset: u32, v: u32) -> Key {
        match (k, v) {
            (Key::Locked, KEY0) => Key::First,
            (Key::First, KEY1) => Key::Open,
            (Key::Open, _) => {
                // Keys written while unlocked: not described.
                sys.strict_unmodelled(self.base + offset, true);
                k
            }
            _ => {
                sys.p.raise_fault(sys, 2, self.base + offset);
                Key::Refused
            }
        }
    }

    /// Program an option halfword: the low byte, with the complement the
    /// controller generates.
    fn program_option(&mut self, sys: &System, addr: u32, size: u32, v: u32, cells: &[Cell<u8>]) {
        let o = (addr - OB_BASE) as usize;
        if self.ctl & OBWEN == 0 {
            sys.strict_unmodelled(addr, true);
            return;
        }
        if self.ob[o..o + size as usize].iter().any(|&b| b != 0xFF) {
            self.stat |= PGERR;
            return;
        }
        for h in 0..(size / 2) as usize {
            let b = (v >> (16 * h)) as u8;
            let k = o + 2 * h;
            self.ob[k] = b;
            self.ob[k + 1] = !b;
            cells[2 * h].set(b);
            cells[2 * h + 1].set(!b);
        }
        if o == 0 && self.ob[0] == 0xA5 && self.spc() {
            // Removing the security protection erases the main flash.
            self.mass_erase(sys);
        } else {
            self.busy(sys, PROGRAM_PS);
        }
    }
}

impl Peripheral for Fmc {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.sync(sys);
        match offset {
            0x00 => self.ws,
            0x0C => self.stat | if self.busy_until.is_some() { BUSY } else { 0 },
            0x10 => {
                let lk = if self.key == Key::Open { 0 } else { LK };
                self.ctl | lk
            }
            0x1C => {
                let oberr = (0..8).any(|i| {
                    let p = [self.loaded[2 * i], self.loaded[2 * i + 1]];
                    p[0] != !p[1] && p != [0xFF, 0xFF]
                });
                u32::from(oberr)
                    | u32::from(self.spc()) << 1
                    | self.option(1) << 2
                    | self.option(2) << 10
                    | self.option(3) << 18
            }
            0x20 => self.wp(),
            0xFC => self.wsen,
            // PID: device-specific; a synthetic value.
            0x100 => 0,
            _ => {
                // KEY0, OBKEY and ADDR0 are write-only.
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        self.sync(sys);
        match offset {
            0x00 => {
                // Bits 3 and 4 are the half-cycle and prefetch enables of
                // the STM32F1 (FLASH_ACR), reserved here. Code written for
                // that family sets them; that they are ignored is INFERRED.
                if v & !0x1F != 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                }
                self.ws = v & 7;
            }
            0x04 => self.key = self.key_step(sys, self.key, offset, v),
            0x08 => {
                self.obkey = self.key_step(sys, self.obkey, offset, v);
                if self.obkey == Key::Open {
                    self.ctl |= OBWEN;
                }
            }
            0x0C => {
                self.stat &= !(v & (PGERR | WPERR | ENDF));
                self.update_irq(sys);
            }
            0x10 => {
                if self.key != Key::Open {
                    return; // locked: CTL0 keeps its value
                }
                if v & !0x16F7 != 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                }
                if self.busy_until.is_some() && (v ^ self.ctl) & 0x77 != 0 {
                    // The operation bits changed during an operation.
                    sys.strict_unmodelled(self.base + offset, true);
                    return;
                }
                if v & LK != 0 {
                    self.key = Key::Locked;
                }
                // OBWEN is set by the keys and cleared by writing 0.
                let obwen = self.ctl & v & OBWEN;
                if obwen == 0 && self.obkey == Key::Open {
                    self.obkey = Key::Locked;
                }
                let started = self.ctl & START != 0;
                self.ctl = v & 0x1477 | obwen;
                if v & START != 0 && !started {
                    self.start(sys);
                }
                self.update_irq(sys);
            }
            0x14 => self.addr = v,
            0xFC => {
                if v & !3 != 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                }
                // WSEN and BPEN are protected by the FMC keys.
                if self.key == Key::Open {
                    self.wsen = v & 3;
                }
            }
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }

    fn flash_store(&mut self, sys: &System, addr: u32, size: u32, v: u32, cells: &[Cell<u8>]) {
        self.sync(sys);
        if size == 1 || addr % size != 0 || self.busy_until.is_some() {
            // Byte or unaligned stores, or a store while BUSY: the manual
            // does not say what happens. Nothing is programmed.
            sys.strict_unmodelled(addr, true);
            return;
        }
        if (OB_BASE..OB_BASE + OB_LEN).contains(&addr) && self.ctl & OBPG != 0 {
            self.program_option(sys, addr, size, v, cells);
        } else if addr.wrapping_sub(self.flash_base) >= self.flash_size
            || self.ctl & PG == 0
            || self.key != Key::Open
        {
            // Not enabled: reported, nothing changes.
            sys.strict_unmodelled(addr, true);
        } else if self.protected(addr) {
            self.stat |= WPERR;
        } else {
            let n = size as usize;
            let erased = cells[..n].iter().all(|c| c.get() == 0xFF);
            // A target that is not erased can only take 0, unless BPEN
            // allows programming single bits.
            if !erased && v != 0 && self.wsen & 2 == 0 {
                self.stat |= PGERR;
            } else {
                for (i, c) in cells[..n].iter().enumerate() {
                    c.set(c.get() & (v >> (8 * i)) as u8);
                }
                self.busy(sys, PROGRAM_PS);
            }
        }
        self.update_irq(sys);
    }

    fn next_event(&self, sys: &System) -> Option<u64> {
        self.busy_until.map(|t| cycle_at(sys, t))
    }

    fn service(&mut self, sys: &System, _now: u64) {
        self.sync(sys);
    }

    /// The option bytes are loaded into the registers at a system reset.
    fn reset_model(&mut self, sys: &System) {
        self.loaded = self.ob;
        self.key = Key::Locked;
        self.obkey = Key::Locked;
        (self.ws, self.wsen, self.stat, self.ctl, self.addr) = (0, 0, 0, 0, 0);
        self.busy_until = None;
        self.update_irq(sys);
    }

    /// An erase or programming operation is running.
    fn is_enabled(&self) -> bool {
        self.busy_until.is_some()
    }
}
