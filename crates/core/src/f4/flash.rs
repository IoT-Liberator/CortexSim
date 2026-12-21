//! STM32F4 embedded-flash interface (RM0402 §3.8): ACR, key unlock, CR/SR,
//! programming and sector erase with deterministic busy times. Option bytes
//! are readable; changing them is reported as unmodelled.

use super::F4Hub;
use crate::peripherals::Peripheral;
use crate::system::System;

const BASE: u32 = 0x4002_3C00;
const KEY1: u32 = 0x4567_0123;
const KEY2: u32 = 0xCDEF_89AB;
const OPTKEY1: u32 = 0x0819_2A3B;
const OPTKEY2: u32 = 0x4C5D_6E7F;

/// Busy time per programmed access (STM32F412 datasheet: 16 us typical).
const PROGRAM_US: u64 = 16;
/// Typical sector erase times by size and parallelism (STM32F412
/// datasheet, flash characteristics): 16 KiB 400/300/250 ms, 64 KiB
/// 1200/700/550 ms, 128 KiB 2000/1300/1000 ms for x8/x16/x32 (x64, which
/// needs VPP, is taken as x32). `psize` is CR.PSIZE.
pub fn erase_us(sector: u32, psize: u32) -> u64 {
    let ms = |x8: u64, x16: u64, x32: u64| match psize {
        0 => x8,
        1 => x16,
        _ => x32,
    } * 1000;
    match sector {
        0..=3 => ms(400, 300, 250),
        4 => ms(1200, 700, 550),
        _ => ms(2000, 1300, 1000),
    }
}

/// Sector layout of the 512 KiB parts: 4x16, 1x64, 3x128 KiB.
pub fn sector_range(sector: u32) -> Option<(u32, u32)> {
    let base = 0x0800_0000;
    Some(match sector {
        0..=3 => (base + sector * 0x4000, 0x4000),
        4 => (base + 0x1_0000, 0x1_0000),
        5..=7 => (base + 0x2_0000 + (sector - 5) * 0x2_0000, 0x2_0000),
        _ => return None,
    })
}

pub struct Flash {
    acr: u32,
    key_state: u8,
    optkey_state: u8,
    locked: bool,
    optlocked: bool,
    cr: u32,
    sr: u32,
    optcr: u32,
    busy_until: u64,
}

impl Flash {
    pub fn new() -> Self {
        Flash {
            acr: 0,
            key_state: 0,
            optkey_state: 0,
            locked: true,
            optlocked: true,
            // LOCK (bit 31) is kept in `locked`; CR reads OR it in.
            cr: 0,
            sr: 0,
            optcr: 0x0FFF_AAED,
            busy_until: 0,
        }
    }

    fn busy(&self, now: u64) -> bool {
        now < self.busy_until
    }

    fn finish(&mut self, now: u64, sys: &System) {
        if self.busy_until != 0 && now >= self.busy_until {
            self.busy_until = 0;
            self.sr |= 1; // EOP (set when EOPIE is set; harmless otherwise)
            if self.cr & (1 << 24) != 0 {
                sys.p.nvic.borrow_mut().set_intr_pending(4);
            }
        }
    }

    fn program_started(&mut self, sys: &System, size: u32) {
        let now = F4Hub::now(sys);
        let psize = 1u32 << ((self.cr >> 8) & 3);
        if psize != size {
            self.sr |= 1 << 6; // PGPERR: access size differs from PSIZE
        }
        let cyc = PROGRAM_US * sys.p.f4.clocks.borrow().current().hclk as u64 / 1_000_000;
        self.busy_until = now + cyc.max(1);
        sys.request_resched();
    }
}

impl Default for Flash {
    fn default() -> Self {
        Self::new()
    }
}

impl Peripheral for Flash {
    fn peek(&self, offset: u32) -> Option<u32> {
        match offset {
            0x00 => Some(self.acr),
            0x10 => Some(self.cr),
            _ => None,
        }
    }

    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let now = F4Hub::now(sys);
        self.finish(now, sys);
        match offset {
            0x00 => self.acr,
            0x04 | 0x08 => 0,
            0x0C => self.sr | if self.busy(now) { 1 << 16 } else { 0 },
            0x10 => self.cr | if self.locked { 1 << 31 } else { 0 },
            0x14 => self.optcr | u32::from(self.optlocked),
            _ => {
                sys.strict_unmodelled(BASE + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = F4Hub::now(sys);
        self.finish(now, sys);
        match offset {
            0x00 => {
                self.acr = v & 0x1F0F;
                // ICRST/DCRST are write-only strobes.
                self.acr &= !0x1800;
            }
            0x04 => {
                // A wrong key locks the interface until reset (and raises a
                // bus fault on silicon).
                if self.locked {
                    match (self.key_state, v) {
                        (0, KEY1) => self.key_state = 1,
                        (1, KEY2) => {
                            self.key_state = 0;
                            self.locked = false;
                        }
                        _ => {
                            self.key_state = 2;
                            sys.strict_unmodelled(BASE + offset, true);
                        }
                    }
                }
            }
            0x08 => {
                match (self.optkey_state, v) {
                    (0, OPTKEY1) => self.optkey_state = 1,
                    (1, OPTKEY2) => {
                        self.optkey_state = 0;
                        self.optlocked = false;
                    }
                    _ => self.optkey_state = 2,
                }
            }
            0x0C => {
                // Write 1 to clear EOP/OPERR/WRPERR/PGAERR/PGPERR/PGSERR/RDERR.
                self.sr &= !(v & 0x1F3);
            }
            0x10 => {
                if v & (1 << 31) != 0 {
                    self.locked = true;
                }
                if self.locked {
                    // Writes to CR are ignored while locked.
                    self.cr &= !1;
                    sys.p.f4.flash_pg.set(false);
                    return;
                }
                self.cr = v & 0x0301_037F;
                sys.p.f4.flash_pg.set(self.cr & 1 != 0);
                if v & (1 << 16) != 0 {
                    // STRT
                    if self.busy(now) {
                        sys.strict_unmodelled(BASE + offset, true);
                    } else if self.cr & (1 << 2) != 0 {
                        // Mass erase: not used by the purifier firmware.
                        sys.strict_unmodelled(BASE + offset, true);
                    } else if self.cr & (1 << 1) != 0 {
                        let snb = (self.cr >> 3) & 0xF;
                        match sector_range(snb) {
                            Some((addr, len)) => {
                                let psize = (self.cr >> 8) & 3;
                                let cyc = erase_us(snb, psize) * sys.p.f4.clocks.borrow().current().hclk as u64 / 1_000_000;
                                self.busy_until = now + cyc;
                                sys.p.f4.flash_erase_req.borrow_mut().push((addr, len, now, now + cyc));
                                sys.request_resched();
                            }
                            None => self.sr |= 1 << 7, // PGSERR
                        }
                    }
                }
            }
            0x14 => {
                if self.optlocked {
                    return;
                }
                if v & 2 != 0 {
                    // OPTSTRT: programming option bytes.
                    sys.strict_unmodelled(BASE + offset, true);
                }
                self.optlocked = v & 1 != 0;
            }
            _ => sys.strict_unmodelled(BASE + offset, true),
        }
    }

    fn next_event(&self, _sys: &System) -> Option<u64> {
        if self.busy_until != 0 { Some(self.busy_until) } else { None }
    }

    fn reset_model(&mut self, sys: &System) {
        // ACR, CR (locked) and SR back to reset values; an operation in
        // progress ends (what an interrupted erase leaves in the array is
        // `Mcu::torn_erase`).
        let optcr = self.optcr | 1;
        *self = Flash::new();
        self.optcr = optcr;
        sys.p.f4.flash_pg.set(false);
    }

    fn service(&mut self, sys: &System, now: u64) {
        self.finish(now, sys);
    }

    fn flash_program(&mut self, sys: &System, size: u32) {
        self.program_started(sys, size);
    }
}
